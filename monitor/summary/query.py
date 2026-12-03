"""Accelerated historical water queries."""

from monitor.summary.source_validation import source_matches

import sqlite3
import time

from contextlib import closing, ExitStack
from pathlib import Path

from monitor.summary.water import WaterSummary
from monitor.summary.recent import (
    read_water,
    water_is_current,
)
from monitor.summary.storage import (
    read_summaries,
    SCHEMA_VERSION,
    ALGORITHM_VERSION,
)

from monitor.queries.database import (
    query_connection,
    QueryTimeoutError,
    QueryDatabaseError,
)

from monitor.queries.time_range import QueryValidationError

from monitor.queries.water import (
    QUALITY_FILTERS,
    SUSPECT_HEIGHT_CENTI_IN,
)

from monitor.queries.water_aggregate import (
    new_bucket,
    finalize_bucket,
    query_water_aggregate,
)


from monitor.queries.history_partition import (
    ARCHIVE_END_EPOCH,
    remaining_timeout,
)

DAY = 86400
LEVELS = (86400, 3600, 60)


def check_deadline(deadline):
    if time.monotonic() >= deadline:
        raise QueryTimeoutError(
            "Historical query deadline exceeded."
        )


def open_readonly(path):
    uri = Path(path).resolve().as_uri() + "?mode=ro"

    db = sqlite3.connect(
        uri,
        uri=True,
        timeout=1,
    )

    db.row_factory = sqlite3.Row
    db.execute("PRAGMA query_only=ON")

    return db


def compatible(db):
    version = db.execute(
        "PRAGMA user_version"
    ).fetchone()[0]

    if version != SCHEMA_VERSION:
        return False

    metadata = dict(db.execute("""
        SELECT key, value FROM summary_metadata
    """).fetchall())

    return (
        metadata.get("algorithm_version")
        == ALGORITHM_VERSION
        and metadata.get("bucket_alignment") == "UTC"
        and metadata.get("suspect_height_centi_in")
        == str(SUSPECT_HEIGHT_CENTI_IN)
    )


def completed_days(db, start, end):
    first = start // DAY * DAY
    last = (end - 1) // DAY * DAY

    return {
        row[0] for row in db.execute("""
            SELECT day_start_epoch
            FROM water_build_checkpoint
            WHERE day_start_epoch >= ?
              AND day_start_epoch <= ?
        """, (first, last))
    }


def complete_coverage(db, start, end):
    first = start // DAY * DAY
    last = (end - 1) // DAY * DAY
    expected = (last - first) // DAY + 1

    return len(completed_days(db, start, end)) == expected


def raw_segment(raw, start, end, deadline):
    result = WaterSummary()

    cursor = raw.execute("""
        SELECT timestamp_utc, water_height_centi_in
        FROM water_samples
        WHERE timestamp_utc >= ?
          AND timestamp_utc < ?
          AND time_quality = 'resolved'
        ORDER BY timestamp_utc, id
    """, (start, end))

    try:
        for index, row in enumerate(cursor):
            if index % 1024 == 0:
                check_deadline(deadline)

            result.add(
                row["timestamp_utc"],
                row["water_height_centi_in"],
            )
    finally:
        cursor.close()

    return result


def merge_interval(
    raw, db, start, end, deadline, completed=None
):
    result = WaterSummary()
    position = start

    if completed is None:
        completed = completed_days(db, start, end)

    while position < end:
        check_deadline(deadline)

        day = position // DAY * DAY
        boundary = min(end, day + DAY)

        if day not in completed:
            result.merge(raw_segment(
                raw, position, boundary, deadline
            ))
            position = boundary
            continue

        level = next((
            size for size in LEVELS
            if position % size == 0
            and position + size <= boundary
        ), None)

        if level is None:
            stop = min(
                boundary,
                (position // 60 + 1) * 60,
            )

            result.merge(raw_segment(
                raw, position, stop, deadline
            ))

        else:
            stop = boundary // level * level

            # Stop at the next coarser boundary
            # so larger summaries can be used.
            for larger in LEVELS:
                if larger > level:
                    boundary = (
                        position // larger + 1
                    ) * larger

                    stop = min(stop, boundary)

            for _, summary in read_summaries(
                db, level, position, stop
            ):
                check_deadline(deadline)
                result.merge(summary)

        position = stop

    return result


def format_bucket(start, end, summary, quality):
    bucket = new_bucket(start, end)

    observed = summary.observed
    selected = summary.select(quality)

    bucket.update({
        "sample_count": observed.count,
        "valid_count": summary.valid.count,
        "suspect_count": summary.suspect.count,
        "selected_count": selected.count,
        "sum_centi_in": selected.total,
        "min_centi_in": selected.minimum,
        "max_centi_in": selected.maximum,
        "first_centi_in": selected.first_value,
        "last_centi_in": selected.last_value,
        "first_sample_epoch": observed.first_epoch,
        "last_sample_epoch": observed.last_epoch,
        "largest_internal_gap_seconds":
            observed.largest_gap,
    })

    return finalize_bucket(bucket)


def query_optimized_water(
    database,
    summary_database,
    time_range,
    bucket_seconds,
    *,
    quality="valid",
    max_points=1000,
    timeout_seconds=5.0,
    recent_database=None,
):
    deadline = time.monotonic() + timeout_seconds

    if quality not in QUALITY_FILTERS:
        raise QueryValidationError("Invalid quality.")

    if type(bucket_seconds) is not int or bucket_seconds < 1:
        raise QueryValidationError("Invalid bucket duration.")

    if type(max_points) is not int or not 1 <= max_points <= 5000:
        raise QueryValidationError("Invalid point limit.")

    start = time_range.start_epoch
    end = time_range.end_epoch

    first = start // bucket_seconds * bucket_seconds

    count = (
        (end - 1) // bucket_seconds
        - start // bucket_seconds + 1
    )

    if count > max_points:
        raise QueryValidationError(
            "Requested resolution exceeds maximum points."
        )

    if recent_database is not None and end > ARCHIVE_END_EPOCH:
        return query_unified_water(
            database, summary_database, recent_database,
            time_range, bucket_seconds, quality,
            deadline,
        )

    def fallback():
        check_deadline(deadline)

        return query_water_aggregate(
            database,
            time_range,
            bucket_seconds,
            quality=quality,
            max_points=max_points,
            timeout_seconds=deadline - time.monotonic(),
        ), "raw_observations"

    if (
        bucket_seconds < 60
        or summary_database is None
        or not Path(summary_database).is_file()
    ):
        return fallback()

    try:
        with closing(open_readonly(summary_database)) as db:

            db.set_progress_handler(
                lambda: int(time.monotonic() >= deadline),
                1000,
            )

            db.execute("BEGIN")

            if not compatible(db):
                return fallback()

            metadata = dict(db.execute(
                "SELECT key,value FROM summary_metadata"
            ))

            if not source_matches(database, metadata):
                return fallback()

            completed = completed_days(db, start, end)

            if not completed:
                return fallback()

            check_deadline(deadline)

            with query_connection(
                database,
                deadline - time.monotonic(),
            ) as raw:

                raw.execute("BEGIN")

                points = []

                for index in range(count):
                    check_deadline(deadline)

                    left = max(
                        start,
                        first + index * bucket_seconds,
                    )

                    right = min(
                        end,
                        first + (index + 1) * bucket_seconds,
                    )

                    summary = merge_interval(
                        raw, db, left, right, deadline,
                        completed
                    )

                    points.append(format_bucket(
                        left, right, summary, quality
                    ))

                check_deadline(deadline)

                if not source_matches(database, metadata):
                    return fallback()

                return points, "persistent_summaries"

    except sqlite3.Error as exc:
        check_deadline(deadline)

        raise QueryDatabaseError(
            "Historical summary query failed."
        ) from exc


def merge_recent_interval(
    db, start, end, deadline, summaries_current
):
    if not summaries_current:
        return raw_segment(db, start, end, deadline)

    result = WaterSummary()
    position = start

    while position < end:
        check_deadline(deadline)

        level = next((
            size for size in LEVELS
            if position % size == 0
            and position + size <= end
        ), None)

        if level is None:
            stop = min(end, (position // 60 + 1) * 60)
            result.merge(raw_segment(
                db, position, stop, deadline
            ))
        else:
            stop = end // level * level

            for larger in LEVELS:
                if larger > level:
                    stop = min(
                        stop,
                        (position // larger + 1) * larger,
                    )

            result.merge(read_water(
                db, level, position, stop
            ))

        position = stop

    check_deadline(deadline)
    return result


def query_unified_water(
    database, summary_database, recent_database,
    time_range, seconds, quality, deadline,
):
    start = time_range.start_epoch
    end = time_range.end_epoch
    first = start // seconds * seconds
    count = (end - 1) // seconds - first // seconds + 1
    cutoff = ARCHIVE_END_EPOCH

    with ExitStack() as stack:
        recent = stack.enter_context(query_connection(
            recent_database, remaining_timeout(deadline)
        ))
        recent.execute("BEGIN")
        summaries_current = water_is_current(recent)

        archive = None
        summary_db = None
        completed = set()
        metadata = None

        if start < cutoff:
            archive = stack.enter_context(query_connection(
                database, remaining_timeout(deadline)
            ))
            archive.execute("BEGIN")

            if (
                seconds >= 60
                and summary_database is not None
                and Path(summary_database).is_file()
            ):
                candidate = stack.enter_context(
                    closing(open_readonly(summary_database))
                )
                candidate.set_progress_handler(
                    lambda: int(time.monotonic() >= deadline),
                    1000,
                )
                candidate.execute("BEGIN")

                if compatible(candidate):
                    metadata = dict(candidate.execute(
                        "SELECT key,value FROM summary_metadata"
                    ))

                    if source_matches(database, metadata):
                        summary_db = candidate
                        completed = completed_days(
                            summary_db, start, cutoff
                        )

        points = []

        for index in range(count):
            check_deadline(deadline)

            left = max(start, first + index * seconds)
            right = min(end, first + (index + 1) * seconds)

            result = WaterSummary()

            if left < cutoff:
                stop = min(right, cutoff)

                if summary_db is not None:
                    result.merge(merge_interval(
                        archive, summary_db,
                        left, stop, deadline, completed
                    ))
                else:
                    result.merge(raw_segment(
                        archive, left, stop, deadline
                    ))

            if right > cutoff:
                result.merge(merge_recent_interval(
                    recent, max(left, cutoff),
                    right, deadline, summaries_current
                ))

            points.append(format_bucket(
                left, right, result, quality
            ))

        if summary_db is not None:
            if not source_matches(database, metadata):
                raise QueryDatabaseError(
                    "Historical source changed during query."
                )

        check_deadline(deadline)

        return points, (
            "unified_history" if start < cutoff
            else "recent_database"
        )
