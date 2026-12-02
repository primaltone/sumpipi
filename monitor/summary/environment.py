"""Exact, resumable environmental summary generation."""

import argparse
import fcntl
import hashlib
import json
import os
import sqlite3
import time

from contextlib import closing
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

from monitor.app.environment_quality import (
    load_policy,
    sql_classification,
)

from monitor.summary.statistics import Statistics


DAY = 86400
RESOLUTIONS = (60, 3600, DAY)

GROUPS = (
    "valid",
    "suspect",
    "invalid",
    "questionable",
    "all",
)


SCHEMA = """
CREATE TABLE IF NOT EXISTS metadata (
    key TEXT PRIMARY KEY,
    value TEXT NOT NULL
) WITHOUT ROWID;

CREATE TABLE IF NOT EXISTS summaries (
    resolution INTEGER NOT NULL,
    bucket_start INTEGER NOT NULL,
    quality TEXT NOT NULL,
    temperature_json TEXT NOT NULL,
    humidity_json TEXT NOT NULL,
    PRIMARY KEY (
        resolution, bucket_start, quality
    )
) WITHOUT ROWID;

CREATE TABLE IF NOT EXISTS checkpoints (
    day_start INTEGER PRIMARY KEY,
    observed INTEGER NOT NULL,
    valid INTEGER NOT NULL,
    suspect INTEGER NOT NULL,
    invalid INTEGER NOT NULL
);
"""


def identity(source):
    info = source.stat()

    return {
        "path": str(source),
        "device": info.st_dev,
        "inode": info.st_ino,
        "size": info.st_size,
        "mtime_ns": info.st_mtime_ns,
    }


def require_frozen_source(source):
    wal = Path(str(source) + "-wal")

    if wal.exists() and wal.stat().st_size:
        raise RuntimeError(
            "Historical source has a nonempty WAL."
        )


def build_day(raw, db, day, policy):

    expression, parameters = sql_classification(
        policy
    )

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
    """, parameters + (day, day + DAY))

    buckets = {}

    counts = {
        "valid": 0,
        "suspect": 0,
        "invalid": 0,
    }

    try:
        for timestamp, temperature, humidity, quality in cursor:

            counts[quality] += 1

            groups = [quality, "all"]

            if quality != "valid":
                groups.append("questionable")

            minute = timestamp // 60 * 60

            for group in groups:

                key = (60, minute, group)

                if key not in buckets:
                    buckets[key] = (
                        Statistics(),
                        Statistics(),
                    )

                t, h = buckets[key]

                t.add(timestamp, temperature)
                h.add(timestamp, humidity)

    finally:
        cursor.close()

    # Merge minute summaries chronologically into
    # hourly and daily summaries.

    minutes = sorted(buckets.items())

    for (_, minute, group), (t, h) in minutes:

        for resolution in (3600, DAY):

            key = (
                resolution,
                minute // resolution * resolution,
                group,
            )

            if key not in buckets:
                buckets[key] = (
                    Statistics(),
                    Statistics(),
                )

            destination_t, destination_h = buckets[key]

            destination_t.merge(t)
            destination_h.merge(h)

    observed = sum(counts.values())

    for resolution in RESOLUTIONS:

        totals = {group: 0 for group in GROUPS}

        for (r, _, group), (t, h) in buckets.items():

            if r != resolution:
                continue

            if t.count != h.count:
                raise RuntimeError(
                    "Temperature/humidity count mismatch."
                )

            totals[group] += t.count

        expected = {
            **counts,
            "all": observed,
            "questionable":
                counts["suspect"] + counts["invalid"],
        }

        if totals != expected:
            raise RuntimeError(
                "Summary quality accounting mismatch."
            )

    rows = [
        (
            resolution,
            start,
            group,
            json.dumps(asdict(t), separators=(",", ":")),
            json.dumps(asdict(h), separators=(",", ":")),
        )
        for (resolution, start, group), (t, h)
        in buckets.items()
    ]

    with db:

        for resolution in RESOLUTIONS:

            db.execute("""
                DELETE FROM summaries
                WHERE resolution = ?
                  AND bucket_start >= ?
                  AND bucket_start < ?
            """, (
                resolution, day, day + DAY
            ))

        db.executemany("""
            INSERT INTO summaries
            VALUES (?, ?, ?, ?, ?)
        """, rows)

        db.execute("""
            INSERT INTO checkpoints
            VALUES (?, ?, ?, ?, ?)
        """, (
            day,
            observed,
            counts["valid"],
            counts["suspect"],
            counts["invalid"],
        ))

    return observed


def build(source, target, max_days):

    source = Path(source).resolve()
    target = Path(target).resolve()

    if source == target:
        raise RuntimeError(
            "Source and target must differ."
        )

    policy = load_policy()

    lock_path = Path(str(target) + ".build.lock")

    with lock_path.open("a") as lock:

        fcntl.flock(
            lock,
            fcntl.LOCK_EX | fcntl.LOCK_NB,
        )

        require_frozen_source(source)

        initial = identity(source)

        policy_json = json.dumps(
            asdict(policy),
            sort_keys=True,
        )

        expected_metadata = {
            "source_identity": json.dumps(
                initial, sort_keys=True
            ),
            "quality_policy": policy_json,
            "quality_policy_sha256":
                hashlib.sha256(
                    policy_json.encode()
                ).hexdigest(),
            "algorithm_version": "1.0.0",
        }

        fd = os.open(
            target,
            os.O_CREAT | os.O_RDWR,
            0o640,
        )

        os.close(fd)

        with closing(sqlite3.connect(
            source.as_uri() + "?mode=ro",
            uri=True,
            timeout=5,
        )) as raw, closing(sqlite3.connect(
            target, timeout=5,
        )) as db:

            raw.execute("PRAGMA query_only=ON")

            db.execute("PRAGMA journal_mode=WAL")
            db.execute("PRAGMA cache_size=-16384")
            db.executescript(SCHEMA)

            existing = dict(db.execute(
                "SELECT key, value FROM metadata"
            ))

            if existing:

                if any(
                    existing.get(k) != v
                    for k, v in expected_metadata.items()
                ):
                    raise RuntimeError(
                        "Source or policy identity changed."
                    )

            else:
                if db.execute(
                    "SELECT COUNT(*) FROM checkpoints"
                ).fetchone()[0]:
                    raise RuntimeError(
                        "Unidentified existing checkpoints."
                    )

                with db:
                    db.executemany("""
                        INSERT INTO metadata
                        VALUES (?, ?)
                    """, expected_metadata.items())

                    db.execute("PRAGMA user_version=1")

            completed = {
                row[0]
                for row in db.execute(
                    "SELECT day_start FROM checkpoints"
                )
            }

            start = int(datetime(
                2017, 12, 18,
                tzinfo=timezone.utc,
            ).timestamp())

            end = int(datetime(
                2026, 12, 2,
                tzinfo=timezone.utc,
            ).timestamp())

            days = list(range(
                end - DAY,
                start - DAY,
                -DAY,
            ))

            started = time.monotonic()
            processed = 0

            print(
                f"Resuming {len(completed):,}/"
                f"{len(days):,} UTC days",
                flush=True,
            )

            for day in days:

                if day in completed:
                    continue

                require_frozen_source(source)

                if identity(source) != initial:
                    raise RuntimeError(
                        "Historical source changed."
                    )

                raw.execute("BEGIN")

                try:
                    count = build_day(
                        raw, db, day, policy
                    )
                finally:
                    raw.rollback()

                processed += 1

                elapsed = time.monotonic() - started

                date = datetime.fromtimestamp(
                    day, timezone.utc
                ).date()

                print(
                    f"{len(completed)+processed:,}/"
                    f"{len(days):,} days "
                    f"{date} observations={count:,} "
                    f"elapsed={elapsed:.2f}s",
                    flush=True,
                )

                if max_days and processed >= max_days:
                    break

            totals = db.execute("""
                SELECT COUNT(*),
                       SUM(observed),
                       SUM(valid),
                       SUM(suspect),
                       SUM(invalid)
                FROM checkpoints
            """).fetchone()

            print(
                "Checkpoint totals "
                "(days, observed, valid, suspect, invalid):",
                totals,
                flush=True,
            )

            if db.execute(
                "PRAGMA quick_check"
            ).fetchone()[0] != "ok":
                raise RuntimeError(
                    "Summary integrity check failed."
                )

            print(
                "PASS: Summary integrity.",
                flush=True,
            )


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--database", required=True
    )

    parser.add_argument(
        "--summary", required=True
    )

    parser.add_argument(
        "--max-days", type=int, default=5
    )

    args = parser.parse_args()

    if args.max_days < 0:
        parser.error("--max-days must be nonnegative")

    build(
        args.database,
        args.summary,
        args.max_days,
    )


if __name__ == "__main__":
    main()
