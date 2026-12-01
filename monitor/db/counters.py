"""Classify observed pump counter transitions.

Classification does not establish that positive
increments represent genuine new pump activity.
Reset and restoration resolution is a separate layer.
"""

from dataclasses import dataclass
from enum import Enum


UINT64_MAX = (1 << 64) - 1


class TransitionKind(str, Enum):
    BASELINE = "baseline"
    UNCHANGED = "unchanged"
    SINGLE_CYCLE = "single_cycle"
    MULTIPLE_CYCLES = "multiple_cycles"
    DISCONTINUITY = "discontinuity"
    INCONSISTENT = "inconsistent"


@dataclass(frozen=True, slots=True)
class CounterSample:
    cycles: int
    runtime_ms: int
    timestamp_utc: int | None = None
    timestamp_raw: str = ""
    source_path: str = ""
    source_line: int = 0
    source_offset: int = 0

    def __post_init__(self):
        for value in (self.cycles, self.runtime_ms):
            if (
                type(value) is not int
                or not 0 <= value <= UINT64_MAX
            ):
                raise ValueError("Invalid uint64 counter")

        if (
            self.timestamp_utc is not None
            and type(self.timestamp_utc) is not int
        ):
            raise ValueError("Invalid UTC timestamp")

        if self.source_line < 0 or self.source_offset < 0:
            raise ValueError("Invalid source location")

    @classmethod
    def from_record(
        cls,
        record,
        *,
        source_path="",
        source_line=0,
        source_offset=0
    ):
        def read_counter(integer_key, text_key):
            value = record[integer_key]

            if value is not None:
                return value

            return int(record[text_key])

        return cls(
            cycles=read_counter(
                "cycle_count",
                "cycles_overflow_text"
            ),
            runtime_ms=read_counter(
                "runtime_ms",
                "runtime_overflow_text"
            ),
            timestamp_utc=record["timestamp_utc"],
            timestamp_raw=record["timestamp_raw"],
            source_path=source_path,
            source_line=source_line,
            source_offset=source_offset
        )


@dataclass(frozen=True, slots=True)
class TransitionConfig:
    gap_seconds: int = 10
    long_cycle_ms: int = 60000

    def __post_init__(self):
        for value in (
            self.gap_seconds,
            self.long_cycle_ms
        ):
            if type(value) is not int or value <= 0:
                raise ValueError("Invalid threshold")


@dataclass(frozen=True, slots=True)
class CounterTransition:
    previous: CounterSample | None
    current: CounterSample
    kind: TransitionKind
    delta_cycles: int | None
    delta_runtime_ms: int | None
    elapsed_seconds: int | None
    flags: frozenset[str]


def classify_transition(
    previous,
    current,
    *,
    config=None,
    source_gap=False
):
    if config is None:
        config = TransitionConfig()

    flags = set()

    if source_gap:
        flags.add("source_gap")

    if previous is None:
        return CounterTransition(
            previous=None,
            current=current,
            kind=TransitionKind.BASELINE,
            delta_cycles=None,
            delta_runtime_ms=None,
            elapsed_seconds=None,
            flags=frozenset(flags)
        )

    dc = current.cycles - previous.cycles
    dr = current.runtime_ms - previous.runtime_ms

    elapsed = None

    if (
        previous.timestamp_utc is None
        or current.timestamp_utc is None
    ):
        flags.add("unresolved_time")

    else:
        elapsed = (
            current.timestamp_utc
            - previous.timestamp_utc
        )

        if elapsed < 0:
            flags.add("out_of_order")

        elif elapsed == 0:
            flags.add("duplicate_timestamp")

        elif elapsed > config.gap_seconds:
            flags.add("monitoring_gap")

    if dc == 0 and dr == 0:
        kind = TransitionKind.UNCHANGED

    elif dc == 1 and dr > 0:
        kind = TransitionKind.SINGLE_CYCLE

        if dr >= config.long_cycle_ms:
            flags.add("long_cycle_candidate")

    elif dc > 1 and dr > 0:
        kind = TransitionKind.MULTIPLE_CYCLES

    elif dc < 0 and dr < 0:
        kind = TransitionKind.DISCONTINUITY

        if current.cycles == 0 and current.runtime_ms == 0:
            flags.add("reset_to_zero")

    else:
        kind = TransitionKind.INCONSISTENT

    return CounterTransition(
        previous=previous,
        current=current,
        kind=kind,
        delta_cycles=dc,
        delta_runtime_ms=dr,
        elapsed_seconds=elapsed,
        flags=frozenset(flags)
    )
