"""Distance sensor measurement quality monitoring."""

import json
import math

from dataclasses import dataclass
from pathlib import Path

from .alarm_engine import Confirmation


DEFAULT_CONFIG = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "sensor_quality.json"
)


@dataclass(frozen=True)
class SensorQualityConfig:
    schema_version: int = 1
    suspect_water_height_in: float = 32.0
    fault_samples: int = 6
    fault_seconds: float = 5.0
    recovery_samples: int = 11
    recovery_seconds: float = 10.0
    max_sample_gap_seconds: float = 3.0
    repeat_seconds: float = 300.0

    def __post_init__(self):
        if (
            type(self.schema_version) is not int
            or self.schema_version != 1
        ):
            raise ValueError("Unsupported schema version")

        for name in (
            "fault_samples",
            "recovery_samples",
        ):
            value = getattr(self, name)

            if type(value) is not int or value < 2:
                raise ValueError(f"Invalid {name}")

        for name in (
            "suspect_water_height_in",
            "fault_seconds",
            "recovery_seconds",
            "max_sample_gap_seconds",
            "repeat_seconds",
        ):
            value = getattr(self, name)

            if (
                type(value) not in (int, float)
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"Invalid {name}")


def load_quality_config(path=DEFAULT_CONFIG):
    with Path(path).open(encoding="utf-8") as f:
        return SensorQualityConfig(**json.load(f))


@dataclass(frozen=True)
class QualityResult:
    quality: str
    usable_for_alarm: bool
    new_sample: bool
    fault_active: bool
    event: str | None
    suspect_samples: int
    fault_count: int
    fault_duration_seconds: float | None


class SensorQualityEngine:
    """Track suspect measurements independently of water alarms."""

    def __init__(self, config=None):
        self.config = config or SensorQualityConfig()

        self.fault_active = False
        self.suspect_samples = 0
        self.fault_count = 0

        self.fault_started_at = None
        self.last_event_time = None

        self.last_sample_id = None
        self.last_sample_time = None
        self.last_evaluation_time = None

        self.suspect = Confirmation()
        self.recovery = Confirmation()

    def _result(
        self,
        quality,
        usable,
        new_sample,
        now,
        event=None,
        duration=None,
    ):
        if duration is None and self.fault_active:
            duration = now - self.fault_started_at

        return QualityResult(
            quality=quality,
            usable_for_alarm=usable,
            new_sample=new_sample,
            fault_active=self.fault_active,
            event=event,
            suspect_samples=self.suspect_samples,
            fault_count=self.fault_count,
            fault_duration_seconds=duration,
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
        cfg = self.config

        if (
            not fresh
            or sample_id is None
            or type(water_height_in) not in (int, float)
            or not math.isfinite(water_height_in)
        ):
            self.suspect.reset()
            self.recovery.reset()
            self.last_sample_time = None

            return self._result(
                "unavailable", False, False, now
            )

        if (
            self.last_sample_time is not None
            and now - self.last_sample_time
            > cfg.max_sample_gap_seconds
        ):
            self.suspect.reset()
            self.recovery.reset()
            self.last_sample_time = None

        if (
            self.last_sample_id is not None
            and sample_id <= self.last_sample_id
        ):
            return self._result(
                "duplicate", False, False, now
            )

        self.last_sample_id = sample_id
        self.last_sample_time = now

        is_suspect = (
            water_height_in
            >= cfg.suspect_water_height_in
        )

        self.suspect.update(is_suspect, now)
        self.recovery.update(not is_suspect, now)

        if is_suspect:
            self.suspect_samples += 1

            confirmed = self.suspect.confirmed(
                cfg.fault_samples,
                cfg.fault_seconds,
                now,
            )

            if confirmed and not self.fault_active:
                self.fault_active = True
                self.fault_count += 1
                self.fault_started_at = (
                    self.suspect.started_at
                )
                self.last_event_time = now

                return self._result(
                    "suspect",
                    False,
                    True,
                    now,
                    "sensor_fault",
                )

            if (
                confirmed
                and self.fault_active
                and now - self.last_event_time
                >= cfg.repeat_seconds
            ):
                self.last_event_time = now

                return self._result(
                    "suspect",
                    False,
                    True,
                    now,
                    "sensor_fault_reminder",
                )

            return self._result(
                "suspect", False, True, now
            )

        if (
            self.fault_active
            and self.recovery.confirmed(
                cfg.recovery_samples,
                cfg.recovery_seconds,
                now,
            )
        ):
            duration = now - self.fault_started_at

            self.fault_active = False
            self.fault_started_at = None
            self.last_event_time = now

            return self._result(
                "plausible",
                True,
                True,
                now,
                "sensor_recovery",
                duration,
            )

        # Plausible high-water measurements remain
        # eligible for alarms even during a sensor fault.

        return self._result(
            "plausible", True, True, now
        )
