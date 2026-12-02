"""Indexed projection of reconstructed pump activity."""

import argparse
import os
import sqlite3
import time

from contextlib import closing
from pathlib import Path


SCHEMA = """
CREATE TABLE metadata (
    key TEXT PRIMARY KEY,
    value TEXT NOT NULL
) WITHOUT ROWID;

CREATE TABLE activity (
    id INTEGER PRIMARY KEY,
    run_id INTEGER NOT NULL,
    completion_epoch INTEGER,
    time_quality TEXT NOT NULL,
    status TEXT NOT NULL,
    cycle_count INTEGER NOT NULL,
    runtime_ms INTEGER NOT NULL,
    flags_json TEXT
);

CREATE INDEX idx_activity_range
ON activity (
    run_id,
    status,
    time_quality,
    completion_epoch
);

CREATE INDEX idx_activity_range_covering
ON activity (
    run_id,
    status,
    time_quality,
    completion_epoch,
    cycle_count,
    runtime_ms
);
"""


def build(source, target):

    source = Path(source).resolve()
    target = Path(target).resolve()

    if source == target:
        raise RuntimeError(
            "Source and target must differ."
        )

    if target.exists():
        raise RuntimeError(
            "Projection already exists. "
            "Validate it before rebuilding."
        )

    temporary = target.with_name(
        target.name + ".building"
    )

    if temporary.exists():
        raise RuntimeError(
            "Incomplete projection exists."
        )

    started = time.monotonic()

    try:
        with closing(sqlite3.connect(
            source.as_uri() + "?mode=ro",
            uri=True,
            timeout=5,
        )) as raw:

            raw.row_factory = sqlite3.Row
            raw.execute("PRAGMA query_only=ON")
            raw.execute("BEGIN")

            run = raw.execute("""
                SELECT id, status,
                       algorithm_version,
                       completed_at
                FROM reconstruction_runs
                WHERE status = 'complete'
                ORDER BY id DESC
                LIMIT 1
            """).fetchone()

            if run is None:
                raise RuntimeError(
                    "No complete reconstruction."
                )

            expected = [
                tuple(row)
                for row in raw.execute("""
                    SELECT status,
                           COUNT(*),
                           SUM(cycle_count),
                           SUM(runtime_ms)
                    FROM pump_activity
                    WHERE run_id = ?
                    GROUP BY status
                    ORDER BY status
                """, (run["id"],))
            ]

            print(
                "Source reconstruction:",
                dict(run),
                flush=True,
            )

            print(
                "Expected totals:", expected,
                flush=True,
            )

            fd = os.open(
                temporary,
                os.O_CREAT | os.O_EXCL | os.O_RDWR,
                0o640,
            )
            os.close(fd)

            with closing(sqlite3.connect(
                temporary
            )) as db:

                db.executescript(SCHEMA)

                db.execute(
                    "PRAGMA user_version=1"
                )

                db.execute("BEGIN")

                cursor = raw.execute("""
                    SELECT a.id,
                           a.run_id,
                           w.timestamp_utc,
                           w.time_quality,
                           a.status,
                           a.cycle_count,
                           a.runtime_ms,
                           a.flags_json
                    FROM pump_activity AS a
                    JOIN water_samples AS w
                      ON w.id = a.current_sample_id
                    WHERE a.run_id = ?
                    ORDER BY a.id
                """, (run["id"],))

                count = 0

                try:
                    while True:
                        rows = cursor.fetchmany(5000)

                        if not rows:
                            break

                        db.executemany("""
                            INSERT INTO activity
                            VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                        """, rows)

                        count += len(rows)

                        if count % 50000 == 0:
                            print(
                                f"Copied {count:,} records",
                                flush=True,
                            )
                finally:
                    cursor.close()

                actual = db.execute("""
                    SELECT status,
                           COUNT(*),
                           SUM(cycle_count),
                           SUM(runtime_ms)
                    FROM activity
                    GROUP BY status
                    ORDER BY status
                """).fetchall()

                if actual != expected:
                    raise RuntimeError(
                        "Projection totals mismatch."
                    )

                info = source.stat()

                metadata = {
                    "source_path": str(source),
                    "source_device": str(info.st_dev),
                    "source_inode": str(info.st_ino),
                    "source_size": str(info.st_size),
                    "source_mtime_ns": str(info.st_mtime_ns),
                    "run_id": str(run["id"]),
                    "run_status": run["status"],
                    "algorithm_version":
                        run["algorithm_version"],
                    "completed_at":
                        str(run["completed_at"]),
                    "record_count": str(count),
                }

                db.executemany("""
                    INSERT INTO metadata
                    VALUES (?, ?)
                """, metadata.items())

                db.commit()

                assert db.execute(
                    "PRAGMA quick_check"
                ).fetchone()[0] == "ok"

                print(
                    "PASS: Exact projection totals:",
                    actual,
                    flush=True,
                )

        os.replace(temporary, target)

        print(
            f"COMPLETE: {count:,} records "
            f"in {time.monotonic()-started:.2f}s",
            flush=True,
        )

    except BaseException:
        temporary.unlink(missing_ok=True)
        raise


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--database", required=True
    )

    parser.add_argument(
        "--projection", required=True
    )

    args = parser.parse_args()

    build(args.database, args.projection)


if __name__ == "__main__":
    main()
