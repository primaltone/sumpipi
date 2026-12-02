"""Create historical UTC query indexes."""

import fcntl
import sqlite3
import time

from pathlib import Path


DATABASE = Path.home() / "data/sumppi.db"

INDEXES = (
    (
        "idx_water_utc_time",
        "water_samples",
        "timestamp_utc",
    ),
    (
        "idx_environment_utc_time",
        "environment_samples",
        "timestamp_utc",
    ),
)


def main():
    lock_path = Path(str(DATABASE) + ".import.lock")

    with lock_path.open("a") as lock:
        fcntl.flock(
            lock.fileno(),
            fcntl.LOCK_EX | fcntl.LOCK_NB,
        )

        if not DATABASE.is_file():
            raise RuntimeError("Production database missing")

        db = sqlite3.connect(
            DATABASE.as_uri() + "?mode=rw",
            uri=True,
            timeout=5,
        )

        try:
            db.execute("PRAGMA busy_timeout=5000")
            db.execute("PRAGMA temp_store=FILE")
            db.execute("PRAGMA cache_size=-32768")

            completed = db.execute("""
                SELECT COUNT(*)
                FROM reconstruction_runs
                WHERE status = 'complete'
            """).fetchone()[0]

            if not completed:
                raise RuntimeError(
                    "Completed reconstruction required"
                )

            started = time.monotonic()
            last_progress = started
            operations = 0

            def progress():
                nonlocal last_progress, operations

                operations += 100000
                now = time.monotonic()

                if now - last_progress >= 60:
                    print(
                        f"Indexing heartbeat: "
                        f"elapsed={now-started:.0f}s "
                        f"VM operations~{operations:,}",
                        flush=True,
                    )
                    last_progress = now

                return 0

            db.set_progress_handler(progress, 100000)

            for name, table, column in INDEXES:
                index_start = time.monotonic()

                print(
                    f"Creating {name} on {table}...",
                    flush=True,
                )

                db.execute(
                    f"CREATE INDEX IF NOT EXISTS {name} "
                    f"ON {table}({column})"
                )

                db.commit()

                print(
                    f"Completed {name}: "
                    f"{time.monotonic()-index_start:.1f}s",
                    flush=True,
                )

                plan = db.execute(
                    f"EXPLAIN QUERY PLAN "
                    f"SELECT {column} FROM {table} "
                    f"WHERE {column} >= ? "
                    f"AND {column} < ? "
                    f"ORDER BY {column}",
                    (1795478400, 1796083200),
                ).fetchall()

                for row in plan:
                    print(row, flush=True)

                if not any(name in row[3] for row in plan):
                    raise RuntimeError(
                        f"Expected index not selected: {name}"
                    )

            db.set_progress_handler(None, 0)

            print(
                f"Indexing completed in "
                f"{time.monotonic()-started:.1f}s",
                flush=True,
            )

        finally:
            db.close()


if __name__ == "__main__":
    main()
