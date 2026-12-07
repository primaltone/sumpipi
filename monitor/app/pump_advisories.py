"""Pump advisories evaluated from continuous water and counter observations."""

from collections import deque
from dataclasses import dataclass
from itertools import islice
from math import isfinite
from statistics import median


@dataclass(frozen=True)
class Sample:
    seconds: float
    inches: float
    cycles: int
    runtime: float


class PumpAdvisories:
    """Report state transitions only across continuous, plausible readings."""

    window = 900
    max_gap = 10
    follow_seconds = 12
    attempt_window = 300

    def __init__(self, *, cycle_limit, runtime_limit, attempts, drawdown):
        self.cycle_limit = cycle_limit
        self.runtime_limit = runtime_limit
        self.attempts = attempts
        self.drawdown = drawdown
        self.history = deque()
        self.pending = None
        self.failed_attempts = deque()
        self.unusual = None
        self.ineffective = None

    def observe(self, value):
        previous = self.history[-1] if self.history else None
        if previous is not None and value.seconds == previous.seconds:
            return {}
        if (
            not isfinite(value.seconds)
            or not 0 <= value.inches < 32
            or not isfinite(value.runtime)
            or value.runtime < 0
            or value.cycles < 0
        ):
            return self.break_coverage()
        updates = {}
        if previous is not None and (
            not 0 < value.seconds - previous.seconds <= self.max_gap
            or value.cycles < previous.cycles
            or value.runtime < previous.runtime
        ):
            updates.update(self.break_coverage())
            previous = None

        self.history.append(value)
        boundary = value.seconds - self.window
        while len(self.history) > 1 and self.history[1].seconds <= boundary:
            self.history.popleft()
        first = self.history[0]
        # Count only increments entirely inside the rolling window.
        if first.seconds <= boundary and len(self.history) > 1:
            anchor = self.history[1] if first.seconds < boundary else first
            cycles, runtime = value.cycles - anchor.cycles, value.runtime - anchor.runtime
            active = cycles >= self.cycle_limit or runtime >= self.runtime_limit
            self.transition(updates, "unusual", active)

        if self.failed_attempts and len(self.history) >= 3:
            floor = median(sample.inches for sample in islice(reversed(self.history), 3))
            if self.failed_attempts[-1][1] - floor >= self.drawdown:
                self.failed_attempts.clear()
                self.transition(updates, "ineffective", False)

        if previous is not None and value.cycles > previous.cycles:
            self.register_attempt(value, previous, updates)
        if self.pending is not None and value.seconds >= self.pending[0] + self.follow_seconds:
            self.assess_attempt(updates)

        return updates

    def transition(self, updates, key, state):
        if state != getattr(self, key):
            setattr(self, key, state)
            updates[key] = state

    def break_coverage(self):
        self.history.clear()
        self.pending = None
        self.failed_attempts.clear()
        return self.ineffective_unknown(include_unusual=True)

    def ineffective_unknown(self, *, include_unusual=False):
        updates = {}
        self.transition(updates, "ineffective", None)
        if include_unusual:
            self.transition(updates, "unusual", None)
        return updates

    def register_attempt(self, value, previous, updates):
        before = [
            sample.inches
            for sample in reversed(self.history)
            if value.seconds - 24 <= sample.seconds <= value.seconds - 8
        ]
        if (self.pending is not None or value.cycles != previous.cycles + 1
                or value.runtime <= previous.runtime or len(before) < 3):
            self.pending = None
            self.failed_attempts.clear()
            updates.update(self.ineffective_unknown())
            return
        self.pending = value.seconds, median(before)

    def assess_attempt(self, updates):
        at, baseline = self.pending
        self.pending = None
        follow = [
            sample.inches
            for sample in self.history
            if at - 3 <= sample.seconds <= at + self.follow_seconds
        ]
        if len(follow) < 3:
            self.failed_attempts.clear()
            updates.update(self.ineffective_unknown())
            return
        floor = min(median(follow[i:i+3]) for i in range(len(follow) - 2))
        if baseline < 11.5 or baseline - floor >= self.drawdown:
            self.failed_attempts.clear()
            self.transition(updates, "ineffective", False)
            return
        attempts = self.failed_attempts
        while attempts and at - attempts[0][0] > self.attempt_window:
            attempts.popleft()
        attempts.append((at, floor))
        if len(attempts) >= self.attempts and floor - attempts[0][1] >= 0.5:
            self.transition(updates, "ineffective", True)
