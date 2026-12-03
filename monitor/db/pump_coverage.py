"""Conservative pump counter observation coverage."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Observation:
    epoch: int
    cycles: int
    runtime_ms: int
    trusted: bool = True
    discontinuity: bool = False


@dataclass(frozen=True)
class CoverageInterval:
    start: int
    end: int


class CoverageBuilder:
    """Build intervals from observations in reconstruction order."""

    def __init__(self, gap_seconds=10):
        if gap_seconds <= 0:
            raise ValueError("gap_seconds must be positive")
        self.gap_seconds = gap_seconds
        self.previous = None
        self.start = None

    @staticmethod
    def valid(observation):
        return (
            observation.trusted
            and type(observation.epoch) is int
            and type(observation.cycles) is int
            and type(observation.runtime_ms) is int
            and observation.cycles >= 0
            and observation.runtime_ms >= 0
        )

    def finish(self):
        interval = None
        if (
            self.previous is not None
            and self.start is not None
            and self.previous.epoch > self.start
        ):
            interval = CoverageInterval(
                self.start, self.previous.epoch
            )
        self.previous = None
        self.start = None
        return interval

    def feed(self, observation):
        if not self.valid(observation):
            return self.finish()

        previous = self.previous

        if previous is None:
            self.previous = observation
            self.start = observation.epoch
            return None

        elapsed = observation.epoch - previous.epoch
        cycles = observation.cycles - previous.cycles
        runtime = observation.runtime_ms - previous.runtime_ms

        continuous = (
            not observation.discontinuity
            and 0 <= elapsed <= self.gap_seconds
            and cycles >= 0
            and runtime >= 0
            and ((cycles == 0) == (runtime == 0))
            and (elapsed > 0 or cycles == 0)
        )

        if continuous:
            self.previous = observation
            return None

        interval = self.finish()
        self.previous = observation
        self.start = observation.epoch
        return interval


def build_coverage(observations, gap_seconds=10):
    builder = CoverageBuilder(gap_seconds)
    for observation in observations:
        interval = builder.feed(observation)
        if interval is not None:
            yield interval

    interval = builder.finish()
    if interval is not None:
        yield interval
