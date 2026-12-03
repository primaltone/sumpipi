"""Exact environmental queries using persistent summaries."""

import hashlib
import json
import sqlite3
import time

from contextlib import closing
from dataclasses import asdict
from pathlib import Path

from monitor.app.environment_quality import (
    load_policy,
    sql_classification,
)

from monitor.queries.database import (
    query_connection,
    QueryDatabaseError,
)

from monitor.queries.environment import (
    query_environment,
    format_statistics,
)

from monitor.summary.statistics import Statistics

from monitor.summary.query import (
    check_deadline,
    open_readonly,
    LEVELS,
    DAY,
)

from monitor.summary.source_validation import source_matches


def new_bucket():
    return {
        "temperature": Statistics(),
        "humidity": Statistics(),
        "valid": 0,
        "suspect": 0,
        "invalid": 0,
    }


def raw_segment(raw, bucket, start, end,
                quality, policy, deadline):

    expression, parameters = sql_classification(policy)

    cursor = raw.execute("""
        SELECT timestamp_utc,
               temperature_centi_f,
               humidity_centi_pct,
    """ + expression + """ AS quality
        FROM environment_samples
        WHERE timestamp_utc >= ?
          AND timestamp_utc < ?
          AND time_quality = 'resolved'
        ORDER BY timestamp_utc, id
    """, parameters + (start, end))

    try:
        for index, row in enumerate(cursor):

            if index % 1024 == 0:
                check_deadline(deadline)

            timestamp, temperature, humidity, status = row

            bucket[status] += 1

            selected = (
                quality == "all"
                or quality == "valid" and status == "valid"
                or quality == "suspect" and status != "valid"
            )

            if selected:
                bucket["temperature"].add(timestamp, temperature)
                bucket["humidity"].add(timestamp, humidity)

    finally:
        cursor.close()


def summary_segment(db, bucket, level, start,
                    end, quality, deadline):

    group = {
        "valid": "valid",
        "suspect": "questionable",
        "all": "all",
    }[quality]

    cursor = db.execute("""
        SELECT quality, temperature_json, humidity_json
        FROM summaries
        WHERE resolution = ?
          AND bucket_start >= ?
          AND bucket_start < ?
          AND quality IN ('valid','suspect','invalid',?)
        ORDER BY bucket_start, quality
    """, (level, start, end, group))

    try:
        for status, temperature, humidity in cursor:

            check_deadline(deadline)

            t = Statistics(**json.loads(temperature))

            if status in ("valid", "suspect", "invalid"):
                bucket[status] += t.count

            if status == group:
                h = Statistics(**json.loads(humidity))

                if t.count != h.count:
                    raise ValueError("Summary count mismatch.")

                bucket["temperature"].merge(t)
                bucket["humidity"].merge(h)

    finally:
        cursor.close()


def format_bucket(bucket, start, end):

    t = bucket["temperature"]
    h = bucket["humidity"]

    observed = (
        bucket["valid"]
        + bucket["suspect"]
        + bucket["invalid"]
    )

    return {
        "start_epoch": start,
        "end_epoch": end,
        "sample_count": t.count,
        "selected_count": t.count,
        "observed_count": observed,
        "valid_count": bucket["valid"],
        "suspect_count": bucket["suspect"],
        "invalid_count": bucket["invalid"],
        "coverage_status": (
            "observed" if t.count
            else "filtered" if observed
            else "missing"
        ),
        "temperature_f": format_statistics(t),
        "humidity_pct": format_statistics(h),
        "first_sample_epoch": t.first_epoch,
        "last_sample_epoch": t.last_epoch,
        "largest_internal_gap_seconds": t.largest_gap,
    }


def query_optimized_environment(
    database,
    summary_database,
    options,
    timeout_seconds=5.0,
    policy=None,
):

    policy = policy or load_policy()
    deadline = time.monotonic() + timeout_seconds

    def fallback():
        check_deadline(deadline)

        return query_environment(
            database,
            options,
            deadline - time.monotonic(),
            policy=policy,
        ), "historical_database"

    if (
        options.resolution == "raw"
        or options.bucket_seconds < 60
        or summary_database is None
        or not Path(summary_database).is_file()
    ):
        return fallback()

    start = options.time_range.start_epoch
    end = options.time_range.end_epoch
    seconds = options.bucket_seconds
    first = start // seconds * seconds

    count = (
        (end - 1) // seconds
        - start // seconds + 1
    )

    try:
        with closing(open_readonly(summary_database)) as db:

            db.set_progress_handler(
                lambda: int(time.monotonic() >= deadline),
                1000,
            )

            db.execute("BEGIN")

            metadata = dict(db.execute(
                "SELECT key,value FROM metadata"
            ))

            policy_json = json.dumps(
                asdict(policy), sort_keys=True
            )

            if (
                db.execute("PRAGMA user_version").fetchone()[0] != 1
                or metadata.get("algorithm_version") != "1.0.0"
                or metadata.get("quality_policy") != policy_json
                or metadata.get("quality_policy_sha256")
                    != hashlib.sha256(policy_json.encode()).hexdigest()
                or not source_matches(database, metadata)
            ):
                return fallback()

            completed = {
                row[0] for row in db.execute("""
                    SELECT day_start FROM checkpoints
                    WHERE day_start >= ?
                      AND day_start <= ?
                """, (
                    start // DAY * DAY,
                    (end - 1) // DAY * DAY,
                ))
            }

            if not completed:
                return fallback()

            points = []

            with query_connection(
                database, deadline - time.monotonic()
            ) as raw:

                raw.execute("BEGIN")

                for index in range(count):

                    check_deadline(deadline)

                    left = max(start, first + index * seconds)
                    right = min(end, first + (index + 1) * seconds)

                    bucket = new_bucket()
                    position = left

                    while position < right:

                        check_deadline(deadline)

                        day = position // DAY * DAY
                        boundary = min(right, day + DAY)

                        level = next((
                            size for size in LEVELS
                            if day in completed
                            and position % size == 0
                            and position + size <= boundary
                        ), None)

                        if level is None:

                            stop = (
                                boundary
                                if day not in completed
                                else min(
                                    boundary,
                                    (position // 60 + 1) * 60,
                                )
                            )

                            raw_segment(
                                raw, bucket, position, stop,
                                options.quality, policy, deadline,
                            )

                        else:

                            stop = boundary // level * level

                            for larger in LEVELS:
                                if larger > level:
                                    stop = min(
                                        stop,
                                        (position // larger + 1) * larger,
                                    )

                            summary_segment(
                                db, bucket, level, position, stop,
                                options.quality, deadline,
                            )

                        position = stop

                    points.append(
                        format_bucket(bucket, left, right)
                    )

                if not source_matches(database, metadata):
                    return fallback()

                check_deadline(deadline)

            return points, "persistent_summaries"

    except (sqlite3.Error, ValueError, TypeError, KeyError) as exc:

        check_deadline(deadline)

        raise QueryDatabaseError(
            "Environmental summary query failed."
        ) from exc
