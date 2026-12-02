"""Validate water completion and build environmental summaries."""

import os
import fcntl
import json
import signal
import shutil
import sqlite3

from contextlib import closing
from pathlib import Path
from datetime import datetime, timezone

from monitor.summary.environment import build
from monitor.summary.build_cli import source_identity


ROOT = Path.home() / "data"

SOURCE = ROOT / "sumppi.db"
WATER = ROOT / "sumppi-summary.db"
ENVIRONMENT = ROOT / "sumppi-environment-summary.db"

DAY = 86400

FIRST = int(datetime(
    2017, 12, 18,
    tzinfo=timezone.utc,
).timestamp())

END = int(datetime(
    2026, 12, 2,
    tzinfo=timezone.utc,
).timestamp())

EXPECTED_DAYS = set(range(FIRST, END, DAY))


def open_readonly(path):
    return sqlite3.connect(
        path.resolve().as_uri() + "?mode=ro",
        uri=True,
        timeout=5,
    )


def verify_water():

    with closing(open_readonly(WATER)) as db:

        metadata = dict(db.execute("""
            SELECT key, value
            FROM summary_metadata
        """))

        if metadata.get(
            "historical_build_complete"
        ) != "true":
            raise RuntimeError(
                "Water summary build is incomplete."
            )

        if metadata.get(
            "source_identity"
        ) != source_identity(SOURCE):
            raise RuntimeError(
                "Water source identity mismatch."
            )

        days = {
            row[0]
            for row in db.execute("""
                SELECT day_start_epoch
                FROM water_build_checkpoint
            """)
        }

        if days != EXPECTED_DAYS:
            raise RuntimeError(
                "Water checkpoint coverage mismatch."
            )

    print(
        "PASS: Water completion and source identity.",
        flush=True,
    )


def verify_environment():

    with closing(open_readonly(SOURCE)) as raw:

        registry = raw.execute("""
            SELECT COUNT(*), SUM(valid_records)
            FROM source_files
            WHERE sensor_type = 'environment'
              AND import_status = 'complete'
        """).fetchone()

        if registry != (2487, 41736102):
            raise RuntimeError(
                "Environmental source registry mismatch."
            )

        print(
            "Checking resolved observation count...",
            flush=True,
        )

        resolved = raw.execute("""
            SELECT COUNT(*)
            FROM environment_samples
            WHERE time_quality = 'resolved'
              AND timestamp_utc >= ?
              AND timestamp_utc < ?
        """, (FIRST, END)).fetchone()[0]

    with closing(sqlite3.connect(
        ENVIRONMENT, timeout=5
    )) as db:

        days = {
            row[0]
            for row in db.execute("""
                SELECT day_start FROM checkpoints
            """)
        }

        if days != EXPECTED_DAYS:
            raise RuntimeError(
                "Environmental checkpoint coverage mismatch."
            )

        observed, valid, suspect, invalid = db.execute("""
            SELECT SUM(observed),
                   SUM(valid),
                   SUM(suspect),
                   SUM(invalid)
            FROM checkpoints
        """).fetchone()

        if observed != resolved:
            raise RuntimeError(
                "Resolved observation count mismatch."
            )

        if observed != valid + suspect + invalid:
            raise RuntimeError(
                "Environmental quality accounting mismatch."
            )

        expected = {
            "all": observed,
            "valid": valid,
            "suspect": suspect,
            "invalid": invalid,
            "questionable": suspect + invalid,
        }

        for resolution in (60, 3600, DAY):

            print(
                f"Validating resolution {resolution}s...",
                flush=True,
            )

            totals = dict(db.execute("""
                SELECT quality,
                       SUM(json_extract(
                           temperature_json, '$.count'
                       ))
                FROM summaries
                WHERE resolution = ?
                GROUP BY quality
            """, (resolution,)))

            for group, count in expected.items():

                if totals.get(group, 0) != count:
                    raise RuntimeError(
                        "Environmental summary count mismatch."
                    )

        result = {
            "registered_observations": registry[1],
            "resolved_observations": observed,
            "not_summarized": registry[1] - observed,
            "valid": valid,
            "suspect": suspect,
            "invalid": invalid,
            "valid_percent": valid / observed * 100,
            "days": len(days),
        }

        with db:

            db.execute("""
                INSERT INTO metadata
                VALUES ('historical_build_complete', 'true')
                ON CONFLICT(key)
                DO UPDATE SET value = excluded.value
            """)

            db.execute("""
                INSERT INTO metadata
                VALUES ('quality_report', ?)
                ON CONFLICT(key)
                DO UPDATE SET value = excluded.value
            """, (json.dumps(result),))

        print(
            json.dumps(result, indent=2),
            flush=True,
        )

        print(
            "PASS: Complete environmental summary validation.",
            flush=True,
        )


def stop(signum, frame):
    raise KeyboardInterrupt


def main():

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    if shutil.disk_usage(ROOT).free < 10 * 1024**3:
        raise RuntimeError(
            "At least 10 GiB free space required."
        )

    lock_path = str(SOURCE) + ".import.lock"

    try:

        with os.fdopen(os.open(
            lock_path,
            os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
            0o600,
        ), "a+") as lock:

            fcntl.flock(
                lock,
                fcntl.LOCK_EX | fcntl.LOCK_NB,
            )

            verify_water()

            initial = source_identity(SOURCE)

            build(
                SOURCE,
                ENVIRONMENT,
                max_days=0,
            )

            if source_identity(SOURCE) != initial:
                raise RuntimeError(
                    "Historical source changed."
                )

            verify_environment()

    except KeyboardInterrupt:
        print(
            "Stopped. Completed checkpoints preserved.",
            flush=True,
        )
        return 130

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
