"""Shared historical query time-range utilities."""

import re

from dataclasses import dataclass
from datetime import datetime, timezone


class QueryValidationError(ValueError):
    pass


RESOLUTIONS = {
    "1s": 1,
    "5s": 5,
    "1m": 60,
    "5m": 300,
    "15m": 900,
    "1h": 3600,
    "6h": 21600,
    "1d": 86400,
    "7d": 604800,
    "30d": 2592000,
}

TIMESTAMP_PATTERN = re.compile(
    r"\d{4}-\d{2}-\d{2}T"
    r"\d{2}:\d{2}:\d{2}"
    r"(?:Z|[+-]\d{2}:\d{2})"
)


def _parse_timestamp(value):
    if (
        not isinstance(value, str)
        or TIMESTAMP_PATTERN.fullmatch(value) is None
    ):
        raise QueryValidationError(
            "Timestamp must include an explicit UTC offset."
        )

    try:
        timestamp = datetime.fromisoformat(value)

        return int(
            timestamp.astimezone(timezone.utc).timestamp()
        )

    except (ValueError, OverflowError, OSError):
        raise QueryValidationError(
            "Invalid timestamp."
        ) from None


@dataclass(frozen=True)
class TimeRange:
    start_epoch: int
    end_epoch: int

    def __post_init__(self):
        if self.end_epoch <= self.start_epoch:
            raise QueryValidationError(
                "End must be later than start."
            )

    @property
    def duration_seconds(self):
        return self.end_epoch - self.start_epoch

    @classmethod
    def parse(cls, start, end):
        return cls(
            parse_timestamp(start),
            parse_timestamp(end),
        )


def bucket_count(time_range, bucket_seconds):
    if bucket_seconds <= 0:
        raise QueryValidationError(
            "Bucket duration must be positive."
        )

    # UTC-aligned buckets intersecting [start, end).
    return (
        (time_range.end_epoch - 1) // bucket_seconds
        - time_range.start_epoch // bucket_seconds
        + 1
    )


def select_resolution(
    time_range,
    resolution,
    max_points,
):
    if max_points < 1:
        raise QueryValidationError(
            "Maximum points must be positive."
        )

    if resolution == "raw":
        # Actual row count must be enforced by query layer.
        return "raw", None

    if resolution == "auto":
        for name, seconds in RESOLUTIONS.items():
            if bucket_count(
                time_range, seconds
            ) <= max_points:
                return name, seconds

        raise QueryValidationError(
            "Time range exceeds supported resolution."
        )

    if resolution not in RESOLUTIONS:
        raise QueryValidationError(
            "Unsupported resolution."
        )

    seconds = RESOLUTIONS[resolution]

    if bucket_count(
        time_range, seconds
    ) > max_points:
        raise QueryValidationError(
            "Requested resolution exceeds point limit."
        )

    return resolution, seconds


def parse_timestamp(value):
    """Parse an offset-aware timestamp with strict offsets."""

    if isinstance(value, str) and len(value) >= 6:
        offset = value[-6:]

        if (
            offset[0] in "+-"
            and offset[3] == ":"
            and offset[1:3].isascii()
            and offset[4:6].isascii()
            and offset[1:3].isdigit()
            and offset[4:6].isdigit()
        ):
            hours = int(offset[1:3])
            minutes = int(offset[4:6])

            if hours > 23 or minutes > 59:
                raise QueryValidationError(
                    "Invalid UTC offset."
                )

    return _parse_timestamp(value)
