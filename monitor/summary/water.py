"""Mergeable water measurement summaries."""

from dataclasses import dataclass, field

from monitor.summary.statistics import Statistics
from monitor.queries.water import measurement_quality


@dataclass
class WaterSummary:
    observed: Statistics = field(default_factory=Statistics)
    valid: Statistics = field(default_factory=Statistics)
    suspect: Statistics = field(default_factory=Statistics)

    def add(self, timestamp, height):
        self.observed.add(timestamp, height)

        if measurement_quality(height) == "valid":
            self.valid.add(timestamp, height)
        else:
            self.suspect.add(timestamp, height)

    def merge(self, other):
        self.observed.merge(other.observed)
        self.valid.merge(other.valid)
        self.suspect.merge(other.suspect)

    def select(self, quality):
        if quality == "all":
            return self.observed
        if quality == "valid":
            return self.valid
        if quality == "suspect":
            return self.suspect

        raise ValueError("Invalid measurement quality.")
