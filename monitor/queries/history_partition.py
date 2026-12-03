"""Partition historical requests at the immutable archive boundary."""

from dataclasses import dataclass
from datetime import datetime, timezone
import time

from monitor.queries.database import QueryTimeoutError


ARCHIVE_END_EPOCH = int(
    datetime(
        2026, 12, 1, 5, 0,
        tzinfo=timezone.utc,
    ).timestamp()
)


@dataclass(frozen=True)
class HistoryPartition:
    source: str
    start_epoch: int
    end_epoch: int


def partition_history(
    start,
    end,
    cutoff=ARCHIVE_END_EPOCH,
):
    """Return chronological, nonoverlapping half-open intervals."""
    if start >= end:
        raise ValueError("Invalid historical interval.")

    result = []

    if start < cutoff:
        result.append(HistoryPartition(
            "archive",
            start,
            min(end, cutoff),
        ))

    if end > cutoff:
        result.append(HistoryPartition(
            "recent",
            max(start, cutoff),
            end,
        ))

    return tuple(result)


def remaining_timeout(deadline):
    """Share one query deadline across both databases."""
    remaining = deadline - time.monotonic()

    if remaining <= 0:
        raise QueryTimeoutError(
            "Historical query deadline exceeded."
        )

    return remaining
