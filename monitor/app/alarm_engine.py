"""Independent water-level alarm state machine."""

import json
import math

from dataclasses import dataclass
from enum import Enum
from pathlib import Path


DEFAULT_CONFIG = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "alarm.json"
)


class AlarmState(str, Enum):
    NORMAL = "normal"
    HIGH = "high"
    CRITICAL = "critical"


@dataclass(frozen=True)
class AlarmConfig:
    schema_version: int = 1
    pit_depth_in: float = 21.0
    high_water_in: float = 14.0
    critical_water_in: float = 18.0
    high_water_samples: int = 6
    high_water_seconds: float = 5.0
    critical_water_samples: int = 3
    critical_water_seconds: float = 2.0
    recovery_hysteresis_in: float = 0.5
    recovery_samples: int = 11
    recovery_seconds: float = 10.0
    max_sample_gap_seconds: float = 3.0
    repeat_seconds: float = 300.0

    def __post_init__(self):
        integer_fields = (
            "schema_version",
            "high_water_samples",
            "critical_water_samples",
            "recovery_samples",
        )

        for name in integer_fields:
            value = getattr(self, name)

            if type(value) is not int or value < 1:
                raise ValueError(f"Invalid {name}")

        if self.schema_version != 1:
            raise ValueError("Unsupported schema version")

        numeric_fields = (
            "pit_depth_in",
            "high_water_in",
            "critical_water_in",
            "high_water_seconds",
            "critical_water_seconds",
            "recovery_hysteresis_in",
            "recovery_seconds",
            "max_sample_gap_seconds",
            "repeat_seconds",
        )

        for name in numeric_fields:
            value = getattr(self, name)

            if (
                type(value) not in (int, float)
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"Invalid {name}")

        if not (
            0 < self.high_water_in
            < self.critical_water_in
            < self.pit_depth_in
        ):
            raise ValueError("Invalid alarm thresholds")

        if self.recovery_hysteresis_in >= self.high_water_in:
            raise ValueError("Invalid recovery hysteresis")

        if min(
            self.high_water_samples,
            self.critical_water_samples,
            self.recovery_samples,
        ) < 2:
            raise ValueError(
                "Confirmation requires multiple samples"
            )

    @property
    def recovery_water_in(self):
        return (
            self.high_water_in
            - self.recovery_hysteresis_in
        )


def load_config(path=DEFAULT_CONFIG):
    with Path(path).open(encoding="utf-8") as f:
        return AlarmConfig(**json.load(f))


@dataclass(frozen=True)
class AlarmEvent:
    kind: str
    state: AlarmState
    water_height_in: float
    monotonic_time: float


@dataclass
class Confirmation:
    count: int = 0
    started_at: float | None = None

    def reset(self):
        self.count = 0
        self.started_at = None

    def update(self, condition, now):
        if not condition:
            self.reset()
            return

        if self.count == 0:
            self.started_at = now

        self.count += 1

    def confirmed(self, samples, duration, now):
        return (
            self.started_at is not None
            and self.count >= samples
            and now - self.started_at >= duration
        )


class AlarmEngine:
    """Evaluate distinct, fresh water-level measurements.

    The caller supplies monotonic time and a unique,
    ordered sample identifier. No network operations
    or file writes are performed here.
    """

    def __init__(self, config=None):
        self.config = config or AlarmConfig()
        self.state = AlarmState.NORMAL
        self.high_enabled = True
        self.critical_enabled = True

        self.high = Confirmation()
        self.critical = Confirmation()
        self.recovery = Confirmation()

        self.last_sample_id = None
        self.last_sample_time = None
        self.last_event_time = None
        self.last_evaluation_time = None

    def reset_confirmations(self):
        self.high.reset()
        self.critical.reset()
        self.recovery.reset()

    def _event(self, kind, height, now):
        self.last_event_time = now

        return AlarmEvent(
            kind=kind,
            state=self.state,
            water_height_in=height,
            monotonic_time=now,
        )

    def evaluate(
        self,
        *,
        sample_id,
        water_height_in,
        fresh,
        now,
    ):
        if not math.isfinite(now):
            raise ValueError("Invalid monotonic time")

        if (
            self.last_evaluation_time is not None
            and now < self.last_evaluation_time
        ):
            raise ValueError("Monotonic time moved backward")

        self.last_evaluation_time = now

        # Missing or invalid data cannot confirm an
        # alarm or clear an existing alarm.
        if (
            not fresh
            or sample_id is None
            or water_height_in is None
            or type(water_height_in) not in (int, float)
            or not math.isfinite(water_height_in)
        ):
            self.reset_confirmations()
            self.last_sample_time = None
            return None

        cfg = self.config

        # A gap interrupts continuous confirmation.
        if (
            self.last_sample_time is not None
            and now - self.last_sample_time
            > cfg.max_sample_gap_seconds
        ):
            self.reset_confirmations()
            self.last_sample_time = None

        # Never count the same measurement twice.
        if (
            self.last_sample_id is not None
            and sample_id <= self.last_sample_id
        ):
            return None

        self.last_sample_id = sample_id
        self.last_sample_time = now

        height = water_height_in

        self.high.update(
            height >= cfg.high_water_in,
            now,
        )

        self.critical.update(
            height >= cfg.critical_water_in,
            now,
        )

        self.recovery.update(
            height <= cfg.recovery_water_in,
            now,
        )

        # Critical confirmation takes priority.
        if (
            self.critical_enabled
            and self.state != AlarmState.CRITICAL
            and self.critical.confirmed(
                cfg.critical_water_samples,
                cfg.critical_water_seconds,
                now,
            )
        ):
            self.state = AlarmState.CRITICAL
            self.reset_confirmations()

            return self._event(
                "critical_water", height, now
            )

        if (
            self.high_enabled
            and self.state == AlarmState.NORMAL
            and self.high.confirmed(
                cfg.high_water_samples,
                cfg.high_water_seconds,
                now,
            )
        ):
            self.state = AlarmState.HIGH

            return self._event(
                "high_water", height, now
            )

        if (
            self.state != AlarmState.NORMAL
            and self.recovery.confirmed(
                cfg.recovery_samples,
                cfg.recovery_seconds,
                now,
            )
        ):
            self.state = AlarmState.NORMAL
            self.reset_confirmations()

            return self._event(
                "recovery", height, now
            )

        # Reminders require fresh, distinct samples
        # confirming that water is still elevated.
        if (
            self.state != AlarmState.NORMAL
            and (self.critical_enabled if self.state == AlarmState.CRITICAL
                 else self.high_enabled)
            and self.last_event_time is not None
            and now - self.last_event_time
            >= cfg.repeat_seconds
            and self.high.confirmed(
                cfg.high_water_samples,
                cfg.high_water_seconds,
                now,
            )
        ):
            return self._event(
                "reminder", height, now
            )

        return None
