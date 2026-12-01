"""Exact, mergeable integer measurement statistics."""

from dataclasses import dataclass


@dataclass
class Statistics:
    count: int = 0
    total: int = 0
    minimum: int | None = None
    maximum: int | None = None
    first_value: int | None = None
    last_value: int | None = None
    first_epoch: int | None = None
    last_epoch: int | None = None
    largest_gap: int | None = None

    def add(self, timestamp, value):
        if type(timestamp) is not int:
            raise ValueError("Timestamp must be an integer.")

        if type(value) is not int:
            raise ValueError("Value must be an integer.")

        if self.count == 0:
            self.count = 1
            self.total = value
            self.minimum = value
            self.maximum = value
            self.first_value = value
            self.last_value = value
            self.first_epoch = timestamp
            self.last_epoch = timestamp
            return

        if timestamp < self.last_epoch:
            raise ValueError("Observations are out of order.")

        gap = timestamp - self.last_epoch

        self.largest_gap = (
            gap if self.largest_gap is None
            else max(self.largest_gap, gap)
        )

        self.count += 1
        self.total += value
        self.minimum = min(self.minimum, value)
        self.maximum = max(self.maximum, value)
        self.last_value = value
        self.last_epoch = timestamp

    def merge(self, other):
        """Append chronologically ordered statistics."""

        if not isinstance(other, Statistics):
            raise TypeError("Expected Statistics.")

        if other is self:
            raise ValueError("Cannot merge a summary into itself.")

        if other.count == 0:
            return

        if self.count == 0:
            self.__dict__.update(other.__dict__)
            return

        if other.first_epoch < self.last_epoch:
            raise ValueError("Summaries overlap or are out of order.")

        boundary_gap = other.first_epoch - self.last_epoch

        gaps = [
            gap for gap in (
                self.largest_gap,
                other.largest_gap,
                boundary_gap,
            )
            if gap is not None
        ]

        self.count += other.count
        self.total += other.total
        self.minimum = min(self.minimum, other.minimum)
        self.maximum = max(self.maximum, other.maximum)
        self.last_value = other.last_value
        self.last_epoch = other.last_epoch
        self.largest_gap = max(gaps)

    @property
    def average(self):
        return self.total / self.count if self.count else None
