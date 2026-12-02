"""Resumable production water summary generation."""

import argparse
import fcntl
import json
import os
import shutil
import signal
import sqlite3
import time

from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path

from monitor.summary.builder import build_day
from monitor.summary.storage import connect_summary
from monitor.notifications.ntfy import notify


DAY = 86400


def stop(signum, frame):
    raise KeyboardInterrupt


def utc_date(epoch):
    return datetime.fromtimestamp(
        epoch, timezone.utc
    ).strftime("%Y-%m-%d")


def open_raw(path):
    db = sqlite3.connect(
        path.resolve().as_uri() + "?mode=ro",
        uri=True,
        timeout=5,
    )

    db.row_factory = sqlite3.Row
    db.execute("PRAGMA query_only=ON")
    db.execute("PRAGMA busy_timeout=5000")

    return db


def source_identity(path):
    info = path.stat()

    return json.dumps({
        "path": str(path.resolve()),
        "device": info.st_dev,
        "inode": info.st_ino,
        "size": info.st_size,
        "mtime_ns": info.st_mtime_ns,
    }, sort_keys=True)


def verify_source(raw):
    result = raw.execute("""
        SELECT COUNT(*) AS files,
               SUM(valid_records) AS observations
        FROM source_files
        WHERE sensor_type = 'water'
          AND import_status = 'complete'
    """).fetchone()

    if result["files"] != 3204:
        raise RuntimeError(
            "Unexpected historical water file count."
        )

    if result["observations"] != 54775708:
        raise RuntimeError(
            "Unexpected historical observation count."
        )

    print(
        f"Source: {result['files']:,} files, "
        f"{result['observations']:,} observations",
        flush=True,
    )


def build(args):

    source = args.database.resolve()
    target = args.summary.resolve()

    if source == target:
        raise RuntimeError(
            "Source and summary database must differ."
        )

    target.parent.mkdir(
        parents=True, exist_ok=True
    )

    if shutil.disk_usage(target.parent).free < 10 * 1024**3:
        raise RuntimeError(
            "At least 10 GiB free space required."
        )

    lock_path = str(source) + ".import.lock"

    with os.fdopen(os.open(
        lock_path,
        os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
        0o600,
    ), "a+") as lock:

        fcntl.flock(
            lock, fcntl.LOCK_EX | fcntl.LOCK_NB
        )

        identity = source_identity(source)

        wal = Path(str(source) + "-wal")

        if wal.exists() and wal.stat().st_size:
            raise RuntimeError(
                "Source contains an active WAL."
            )

        with closing(open_raw(source)) as raw, \
                closing(connect_summary(target)) as db:

            verify_source(raw)

            existing = db.execute("""
                SELECT value
                FROM summary_metadata
                WHERE key = 'source_identity'
            """).fetchone()

            if existing is None:

                count = db.execute("""
                    SELECT COUNT(*)
                    FROM water_build_checkpoint
                """).fetchone()[0]

                if count:
                    raise RuntimeError(
                        "Unidentified existing summaries."
                    )

                db.execute("""
                    INSERT INTO summary_metadata
                    VALUES ('source_identity', ?)
                """, (identity,))

                db.commit()

            elif existing["value"] != identity:
                raise RuntimeError(
                    "Historical source changed. "
                    "Revalidation required."
                )

            first = int(datetime(
                2017, 12, 18,
                tzinfo=timezone.utc
            ).timestamp())

            end = int(datetime(
                2026, 12, 2,
                tzinfo=timezone.utc
            ).timestamp())

            total_days = (end - first) // DAY

            completed = {
                row["day_start_epoch"]:
                    row["observation_count"]
                for row in db.execute("""
                    SELECT day_start_epoch,
                           observation_count
                    FROM water_build_checkpoint
                    WHERE day_start_epoch >= ?
                      AND day_start_epoch < ?
                """, (first, end))
            }

            initial_days = len(completed)
            initial_samples = sum(completed.values())

            days = initial_days
            samples = initial_samples

            started = time.monotonic()
            last_report = started
            last_notify = started

            print(
                f"Resuming: {days}/{total_days} days; "
                f"{samples:,} resolved observations",
                flush=True,
            )

            built = 0

            # Build newest history first.
            for day in range(end - DAY, first - DAY, -DAY):

                if day in completed:
                    continue

                if source_identity(source) != identity:
                    raise RuntimeError(
                        "Historical source changed."
                    )

                status, count = build_day(
                    raw, db, day
                )

                days += 1
                samples += count
                built += 1

                now = time.monotonic()
                elapsed = now - started

                rate = built / max(elapsed, 0.001)
                eta = (total_days - days) / rate

                message = (
                    f"{days:,}/{total_days:,} days "
                    f"({days/total_days*100:.2f}%) "
                    f"samples={samples:,} "
                    f"latest={utc_date(day)} "
                    f"rate={rate*60:.1f} days/min "
                    f"ETA={eta/3600:.2f} h"
                )

                if built <= 5 or now-last_report >= 60:
                    print(message, flush=True)
                    last_report = now

                if args.notify_hours > 0 and (
                    now-last_notify
                    >= args.notify_hours*3600
                ):
                    try:
                        notify(
                            message,
                            title="SumpPi water summary progress",
                            channel="development",
                        )
                    except Exception as exc:
                        print(
                            "Progress notification failed:",
                            type(exc).__name__,
                            flush=True,
                        )

                    last_notify = now

                if args.max_days and built >= args.max_days:
                    print(
                        "Benchmark checkpoint complete.",
                        flush=True,
                    )
                    return

            if source_identity(source) != identity:
                raise RuntimeError(
                    "Historical source changed."
                )

            if days != total_days:
                raise RuntimeError(
                    "Incomplete summary coverage."
                )

            daily = db.execute("""
                SELECT
                    COUNT(*) AS buckets,
                    SUM(json_extract(
                        observed_json, '$.count'
                    )) AS observations
                FROM water_summary
                WHERE resolution_seconds = 86400
            """).fetchone()

            if daily["observations"] != samples:
                raise RuntimeError(
                    "Daily summary count mismatch."
                )

            print(
                "Checking summary database integrity...",
                flush=True,
            )

            result = db.execute(
                "PRAGMA quick_check"
            ).fetchone()[0]

            if result != "ok":
                raise RuntimeError(
                    "Summary integrity check failed."
                )

            db.execute("""
                INSERT INTO summary_metadata
                VALUES ('historical_build_complete', 'true')
                ON CONFLICT(key)
                DO UPDATE SET value = excluded.value
            """)

            db.commit()

            print(
                f"COMPLETE: {days:,} UTC days; "
                f"{samples:,} resolved observations; "
                f"{daily['buckets']:,} nonempty daily buckets; "
                f"elapsed={time.monotonic()-started:.1f}s",
                flush=True,
            )


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--database", type=Path, required=True
    )

    parser.add_argument(
        "--summary", type=Path, required=True
    )

    parser.add_argument(
        "--max-days", type=int, default=0
    )

    parser.add_argument(
        "--notify-hours", type=float, default=1
    )

    args = parser.parse_args()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    try:
        build(args)
    except KeyboardInterrupt:
        print(
            "Stopped. Completed checkpoints preserved.",
            flush=True,
        )
        return 130

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
