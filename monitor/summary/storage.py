"""Independent SQLite storage for derived water summaries."""

import json
import sqlite3

from dataclasses import asdict
from pathlib import Path

from monitor.summary.statistics import Statistics
from monitor.summary.water import WaterSummary
from monitor.queries.water import SUSPECT_HEIGHT_CENTI_IN


SCHEMA_VERSION = 1
ALGORITHM_VERSION = "1.0.0"

RESOLUTIONS = (60, 3600, 86400)

SCHEMA = """
CREATE TABLE IF NOT EXISTS summary_metadata (
    key TEXT PRIMARY KEY,
    value TEXT NOT NULL
) WITHOUT ROWID;

CREATE TABLE IF NOT EXISTS water_summary (
    resolution_seconds INTEGER NOT NULL
        CHECK(resolution_seconds IN (60, 3600, 86400)),
    bucket_start_epoch INTEGER NOT NULL,
    observed_json TEXT NOT NULL,
    valid_json TEXT NOT NULL,
    suspect_json TEXT NOT NULL,
    PRIMARY KEY (
        resolution_seconds,
        bucket_start_epoch
    ),
    CHECK(bucket_start_epoch % resolution_seconds = 0)
) WITHOUT ROWID;

CREATE TABLE IF NOT EXISTS water_build_checkpoint (
    day_start_epoch INTEGER PRIMARY KEY,
    source_signature TEXT NOT NULL,
    observation_count INTEGER NOT NULL,
    completed_at_utc TEXT NOT NULL,
    CHECK(day_start_epoch % 86400 = 0)
);
"""


def connect_summary(path):
    path = Path(path).resolve()

    path.parent.mkdir(parents=True, exist_ok=True)

    db = sqlite3.connect(path, timeout=5)

    try:
        db.row_factory = sqlite3.Row

        version = db.execute(
            "PRAGMA user_version"
        ).fetchone()[0]

        if version not in (0, SCHEMA_VERSION):
            raise RuntimeError("Unsupported summary schema.")

        if version == 0:
            existing = db.execute("""
                SELECT COUNT(*)
                FROM sqlite_master
                WHERE type = 'table'
                  AND name NOT LIKE 'sqlite_%'
            """).fetchone()[0]

            if existing:
                raise RuntimeError(
                    "Refusing to initialize a nonempty database."
                )

        db.execute("PRAGMA journal_mode=WAL")
        db.execute("PRAGMA busy_timeout=5000")

        expected = {
            "algorithm_version": ALGORITHM_VERSION,
            "suspect_height_centi_in":
                str(SUSPECT_HEIGHT_CENTI_IN),
            "bucket_alignment": "UTC",
        }

        if version == 0:
            db.executescript(
                "BEGIN IMMEDIATE;\n" + SCHEMA
            )

            db.executemany("""
                INSERT INTO summary_metadata
                VALUES (?, ?)
            """, expected.items())

            db.execute(
                f"PRAGMA user_version={SCHEMA_VERSION}"
            )

            db.commit()

        actual = dict(db.execute("""
            SELECT key, value
            FROM summary_metadata
        """).fetchall())

        for key, value in expected.items():
            if actual.get(key) != value:
                raise RuntimeError(
                    "Summary configuration mismatch: " + key
                )

        return db

    except BaseException:
        db.close()
        raise


def encode_statistics(stats):
    return json.dumps(
        asdict(stats),
        separators=(",", ":"),
        allow_nan=False,
    )


def write_summary(db, resolution, start, summary):
    if resolution not in RESOLUTIONS:
        raise ValueError("Unsupported resolution.")

    if start % resolution:
        raise ValueError("Unaligned bucket.")

    if not summary.observed.count:
        raise ValueError("Cannot persist empty summary.")

    if (
        summary.valid.count + summary.suspect.count
        != summary.observed.count
    ):
        raise ValueError("Measurement count mismatch.")

    db.execute("""
        INSERT INTO water_summary
        VALUES (?, ?, ?, ?, ?)
        ON CONFLICT (
            resolution_seconds,
            bucket_start_epoch
        )
        DO UPDATE SET
            observed_json = excluded.observed_json,
            valid_json = excluded.valid_json,
            suspect_json = excluded.suspect_json
    """, (
        resolution,
        start,
        encode_statistics(summary.observed),
        encode_statistics(summary.valid),
        encode_statistics(summary.suspect),
    ))


def decode_summary(row):
    return WaterSummary(
        observed=Statistics(
            **json.loads(row["observed_json"])
        ),
        valid=Statistics(
            **json.loads(row["valid_json"])
        ),
        suspect=Statistics(
            **json.loads(row["suspect_json"])
        ),
    )


def read_summaries(db, resolution, start, end):
    cursor = db.execute("""
        SELECT *
        FROM water_summary
        WHERE resolution_seconds = ?
          AND bucket_start_epoch >= ?
          AND bucket_start_epoch < ?
        ORDER BY bucket_start_epoch
    """, (resolution, start, end))

    try:
        for row in cursor:
            yield (
                row["bucket_start_epoch"],
                decode_summary(row),
            )
    finally:
        cursor.close()
