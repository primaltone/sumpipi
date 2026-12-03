"""Incremental summaries for append-only recent observations."""

import json
from dataclasses import asdict

from monitor.summary.water import WaterSummary
from monitor.summary.statistics import Statistics

VERSION = 1
LEVELS = (60, 3600, 86400)


def initialize(db):
    db.execute("""
        CREATE INDEX IF NOT EXISTS
            idx_recent_water_samples_quality_time
        ON water_samples(time_quality, timestamp_utc)
    """)

    db.execute("""
        CREATE INDEX IF NOT EXISTS
            idx_recent_environment_samples_quality_time
        ON environment_samples(time_quality, timestamp_utc)
    """)

    db.execute("""
        CREATE TABLE IF NOT EXISTS recent_water_summary (
            resolution INTEGER NOT NULL,
            bucket_start INTEGER NOT NULL,
            payload TEXT NOT NULL CHECK(json_valid(payload)),
            PRIMARY KEY(resolution, bucket_start)
        ) STRICT
    """)

    db.execute("""
        CREATE TABLE IF NOT EXISTS recent_summary_checkpoint (
            sensor TEXT PRIMARY KEY,
            version INTEGER NOT NULL,
            last_sample_id INTEGER NOT NULL
        ) STRICT
    """)


def encode(summary):
    return json.dumps(
        asdict(summary),
        separators=(",", ":"),
        allow_nan=False,
    )


def decode(payload):
    return WaterSummary(**{
        name: Statistics(**values)
        for name, values in json.loads(payload).items()
    })


def read_water(db, resolution, start, end):
    result = WaterSummary()

    for row in db.execute("""
        SELECT payload
        FROM recent_water_summary
        WHERE resolution = ?
          AND bucket_start >= ?
          AND bucket_start < ?
        ORDER BY bucket_start
    """, (resolution, start, end)):
        result.merge(decode(row[0]))

    return result


def store_water(db, resolution, start, summary):
    db.execute("""
        INSERT INTO recent_water_summary
        VALUES (?, ?, ?)
        ON CONFLICT(resolution, bucket_start)
        DO UPDATE SET payload = excluded.payload
    """, (resolution, start, encode(summary)))


def update_water(db):
    """Atomically update affected buckets and checkpoint."""

    if db.in_transaction:
        raise RuntimeError("Unexpected transaction")

    db.execute("BEGIN IMMEDIATE")

    try:
        initialize(db)

        checkpoint = db.execute("""
            SELECT version, last_sample_id
            FROM recent_summary_checkpoint
            WHERE sensor = 'water'
        """).fetchone()

        if checkpoint is not None:
            if checkpoint[0] != VERSION:
                raise RuntimeError("Summary version mismatch")

        previous = checkpoint[1] if checkpoint else 0

        high = db.execute("""
            SELECT COALESCE(MAX(id), 0)
            FROM water_samples
        """).fetchone()[0]

        if high < previous:
            raise RuntimeError("Water source truncated")

        minutes = [
            row[0] for row in db.execute("""
                SELECT DISTINCT timestamp_utc / 60 * 60
                FROM water_samples
                WHERE id > ? AND id <= ?
                  AND time_quality = 'resolved'
                ORDER BY 1
            """, (previous, high))
        ]

        for start in minutes:
            summary = WaterSummary()

            for timestamp, height in db.execute("""
                SELECT timestamp_utc, water_height_centi_in
                FROM water_samples
                WHERE timestamp_utc >= ?
                  AND timestamp_utc < ?
                  AND time_quality = 'resolved'
                ORDER BY timestamp_utc, id
            """, (start, start + 60)):
                summary.add(timestamp, height)

            store_water(db, 60, start, summary)

        hours = sorted({
            start // 3600 * 3600
            for start in minutes
        })

        for start in hours:
            store_water(
                db, 3600, start,
                read_water(db, 60, start, start + 3600),
            )

        days = sorted({
            start // 86400 * 86400
            for start in hours
        })

        for start in days:
            store_water(
                db, 86400, start,
                read_water(db, 3600, start, start + 86400),
            )

        db.execute("""
            INSERT INTO recent_summary_checkpoint
            VALUES ('water', ?, ?)
            ON CONFLICT(sensor) DO UPDATE SET
                version = excluded.version,
                last_sample_id = excluded.last_sample_id
        """, (VERSION, high))

        db.commit()

        return {
            "previous_id": previous,
            "last_id": high,
            "minutes": len(minutes),
            "hours": len(hours),
            "days": len(days),
        }

    except BaseException:
        db.rollback()
        raise


def water_is_current(db):
    tables = {
        row[0] for row in db.execute("""
            SELECT name FROM sqlite_master
            WHERE type = 'table'
              AND name IN (
                  'recent_summary_checkpoint',
                  'recent_water_summary'
              )
        """)
    }

    if len(tables) != 2:
        return False

    checkpoint = db.execute("""
        SELECT version, last_sample_id
        FROM recent_summary_checkpoint
        WHERE sensor = 'water'
    """).fetchone()

    high = db.execute("""
        SELECT COALESCE(MAX(id), 0)
        FROM water_samples
    """).fetchone()[0]

    return (
        checkpoint is not None
        and tuple(checkpoint) == (VERSION, high)
    )
