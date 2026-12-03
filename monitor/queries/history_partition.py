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


def query_partitioned_raw(
    archive, recent, time_range, reader,
    max_points, timeout_seconds,
):
    """Combine bounded raw results under one deadline."""
    from monitor.queries.database import QueryLimitError
    from types import SimpleNamespace

    deadline = time.monotonic() + timeout_seconds
    points = []

    for partition in partition_history(
        time_range.start_epoch,
        time_range.end_epoch,
    ):
        database = (
            archive if partition.source == "archive"
            else recent
        )

        interval = SimpleNamespace(
            start_epoch=partition.start_epoch,
            end_epoch=partition.end_epoch,
        )

        remaining = max_points - len(points)

        rows = reader(
            database,
            interval,
            max(1, remaining),
            remaining_timeout(deadline),
        )

        if len(rows) > remaining:
            raise QueryLimitError(
                "Combined raw result exceeds point limit."
            )

        for row in rows:
            row["sample_source"] = partition.source

        points.extend(rows)

    remaining_timeout(deadline)
    return points
