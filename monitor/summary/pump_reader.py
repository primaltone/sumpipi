"""Read a validated historical pump projection."""

import sqlite3
import time

from contextlib import closing
from pathlib import Path

from monitor.queries.database import (
    QueryLimitError,
    QueryTimeoutError,
)


def source_identity(path):
    path = Path(path).resolve()
    info = path.stat()

    return {
        "source_path": str(path),
        "source_device": str(info.st_dev),
        "source_inode": str(info.st_ino),
        "source_size": str(info.st_size),
        "source_mtime_ns": str(info.st_mtime_ns),
    }


def source_has_wal(path):
    wal = Path(str(Path(path).resolve()) + "-wal")
    try:
        return wal.stat().st_size > 0
    except FileNotFoundError:
        return False


def query_projection(
    source, projection, run, options, timeout
):
    """Return points, or None when projection is unusable."""

    if projection is None:
        return None

    deadline = time.monotonic() + timeout

    try:
        identity = source_identity(source)

        if source_has_wal(source):
            return None

        path = Path(projection).resolve()

        with closing(sqlite3.connect(
            path.as_uri() + "?mode=ro",
            uri=True,
            timeout=1,
        )) as db:

            db.row_factory = sqlite3.Row
            db.execute("PRAGMA query_only=ON")
            db.set_progress_handler(
                lambda: int(
                    time.monotonic() >= deadline
                ),
                1000,
            )

            db.execute("BEGIN")

            if db.execute(
                "PRAGMA user_version"
            ).fetchone()[0] != 1:
                return None

            metadata = dict(db.execute(
                "SELECT key, value FROM metadata"
            ))

            expected = {
                **identity,
                "run_id": str(run["id"]),
                "run_status": run["status"],
                "algorithm_version":
                    run["algorithm_version"],
                "completed_at":
                    str(run["completed_at"]),
            }

            if any(
                metadata.get(k) != v
                for k, v in expected.items()
            ):
                return None

            start = options.time_range.start_epoch
            end = options.time_range.end_epoch

            parameters = (
                run["id"], start, end
            )

            where = """
                FROM activity
                WHERE run_id = ?
                  AND status = 'accepted'
                  AND time_quality = 'resolved'
                  AND completion_epoch >= ?
                  AND completion_epoch < ?
            """

            if options.resolution == "raw":
                rows = db.execute("""
                    SELECT id AS activity_id,
                           completion_epoch,
                           cycle_count,
                           runtime_ms,
                           flags_json
                """ + where + """
                    ORDER BY completion_epoch,
                             activity_id
                    LIMIT ?
                """, parameters + (
                    options.max_points + 1,
                )).fetchall()

                if len(rows) > options.max_points:
                    raise QueryLimitError(
                        "Too many raw activity records."
                    )

                points = [dict(row) for row in rows]

            else:
                seconds = options.bucket_seconds
                first = start // seconds * seconds

                count = (
                    (end - 1) // seconds
                    - start // seconds + 1
                )

                points = [
                    {
                        "start_epoch": max(
                            start, first + i * seconds
                        ),
                        "end_epoch": min(
                            end,
                            first + (i + 1) * seconds
                        ),
                        "cycle_count": 0,
                        "runtime_ms": 0,
                        "activity_records": 0,
                        "coverage_status": "unknown",
                    }
                    for i in range(count)
                ]

                rows = db.execute("""
                    SELECT
                        (completion_epoch - ?) / ?
                            AS bucket,
                        SUM(cycle_count) AS cycles,
                        SUM(runtime_ms) AS runtime,
                        COUNT(*) AS records
                """ + where + """
                    GROUP BY bucket
                """, (
                    first, seconds,
                ) + parameters)

                for row in rows:
                    point = points[row["bucket"]]
                    point["cycle_count"] = row["cycles"]
                    point["runtime_ms"] = row["runtime"]
                    point["activity_records"] = row["records"]

            if source_identity(source) != identity:
                return None

            if source_has_wal(source):
                return None

            if time.monotonic() >= deadline:
                raise QueryTimeoutError(
                    "Pump projection deadline exceeded."
                )

            return points

    except (OSError, sqlite3.Error):
        if time.monotonic() >= deadline:
            raise QueryTimeoutError(
                "Pump projection deadline exceeded."
            ) from None

        return None
