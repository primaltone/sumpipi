"""Validated recent pump activity queries."""

from monitor.db.recent_pump import decode_state
from monitor.queries.database import (
    query_connection,
    fetch_bounded,
    QueryDatabaseError,
)
from monitor.queries.history_partition import (
    ARCHIVE_END_EPOCH,
    remaining_timeout,
)


def validate_checkpoint(db):
    checkpoint = db.execute("""
        SELECT last_sample_id, state_json
        FROM recent_pump_checkpoint
        WHERE id = 1
    """).fetchone()

    high = db.execute("""
        SELECT COALESCE(MAX(id), 0)
        FROM water_samples
    """).fetchone()[0]

    if checkpoint is None or checkpoint[0] != high:
        raise QueryDatabaseError(
            "Recent pump reconstruction is incomplete."
        )

    try:
        engine = decode_state(checkpoint[1])
    except (RuntimeError, ValueError, KeyError, TypeError) as exc:
        raise QueryDatabaseError(
            "Invalid pump reconstruction checkpoint."
        ) from exc

    if engine.suspended:
        raise QueryDatabaseError(
            "Recent pump reconstruction is suspended."
        )

    return engine


def merge_recent_activity(
    database, points, options, deadline
):
    start = options.time_range.start_epoch
    end = options.time_range.end_epoch

    if end <= ARCHIVE_END_EPOCH:
        return points

    left = max(start, ARCHIVE_END_EPOCH)

    with query_connection(
        database, remaining_timeout(deadline)
    ) as db:
        db.execute("BEGIN")
        validate_checkpoint(db)

        where = """
            FROM recent_pump_activity
            WHERE status = 'accepted'
              AND time_quality = 'resolved'
              AND completion_epoch >= ?
              AND completion_epoch < ?
        """

        if options.resolution == "raw":
            remaining = options.max_points - len(points)

            rows = fetch_bounded(
                db,
                """
                SELECT sample_id AS activity_id,
                       completion_epoch,
                       cycle_count,
                       runtime_ms,
                       flags_json
                """ + where + """
                ORDER BY completion_epoch, sample_id
                LIMIT ?
                """,
                (left, end, remaining + 1),
                max_rows=max(1, remaining),
            )

            from monitor.queries.database import QueryLimitError

            if len(rows) > remaining:
                raise QueryLimitError(
                    "Too many raw activity records."
                )

            for point in points:
                point["source"] = "archive"

            points.extend(
                dict(row, source="recent")
                for row in rows
            )

            points.sort(
                key=lambda p: (
                    p["completion_epoch"],
                    p["activity_id"],
                )
            )

        else:
            seconds = options.bucket_seconds
            first = start // seconds * seconds

            rows = db.execute("""
                SELECT (completion_epoch - ?) / ? AS bucket,
                       SUM(cycle_count) AS cycles,
                       SUM(runtime_ms) AS runtime,
                       COUNT(*) AS records
            """ + where + """
                GROUP BY bucket
            """, (first, seconds, left, end))

            for row in rows:
                point = points[row["bucket"]]
                point["cycle_count"] += row["cycles"]
                point["runtime_ms"] += row["runtime"]
                point["activity_records"] += row["records"]

    return points


def merge_recent_statistics(database, totals, deadline):
    with query_connection(
        database, remaining_timeout(deadline)
    ) as db:
        db.execute("BEGIN")
        validate_checkpoint(db)

        rows = db.execute("""
            SELECT status,
                   COUNT(*) AS activity_records,
                   COALESCE(SUM(cycle_count), 0) AS cycles,
                   COALESCE(SUM(runtime_ms), 0) AS runtime_ms
            FROM recent_pump_activity
            GROUP BY status
        """)

        for row in rows:
            target = totals.setdefault(row["status"], {
                "activity_records": 0,
                "cycles": 0,
                "runtime_ms": 0,
            })

            for field in (
                "activity_records", "cycles", "runtime_ms"
            ):
                target[field] += row[field]

    return totals
