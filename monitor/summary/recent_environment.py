"""Incremental environmental summaries."""

import hashlib
import json
import time

from dataclasses import asdict

from monitor.app.environment_quality import (
    load_policy,
    sql_classification,
)
from monitor.summary.statistics import Statistics
from monitor.summary.recent import initialize

VERSION = 1
LEVELS = (86400, 3600, 60)
GROUPS = ("valid", "suspect", "all")
STATUSES = ("valid", "suspect", "invalid")


def policy_identity(policy):
    return hashlib.sha256(
        json.dumps(
            asdict(policy), sort_keys=True
        ).encode()
    ).hexdigest()


def empty():
    return {
        "counts": dict.fromkeys(STATUSES, 0),
        "groups": {
            group: {
                "temperature": Statistics(),
                "humidity": Statistics(),
            }
            for group in GROUPS
        },
    }


def merge(target, source):
    for status in STATUSES:
        target["counts"][status] += source["counts"][status]

    for group in GROUPS:
        for sensor in ("temperature", "humidity"):
            target["groups"][group][sensor].merge(
                source["groups"][group][sensor]
            )


def encode(summary):
    return json.dumps({
        "counts": summary["counts"],
        "groups": {
            group: {
                sensor: asdict(stats)
                for sensor, stats in values.items()
            }
            for group, values in summary["groups"].items()
        },
    }, separators=(",", ":"), allow_nan=False)


def decode(payload):
    result = json.loads(payload)

    result["groups"] = {
        group: {
            sensor: Statistics(**stats)
            for sensor, stats in values.items()
        }
        for group, values in result["groups"].items()
    }

    return result


def read_environment(db, level, start, end):
    result = empty()

    for row in db.execute("""
        SELECT payload
        FROM recent_environment_summary
        WHERE resolution = ?
          AND bucket_start >= ?
          AND bucket_start < ?
        ORDER BY bucket_start
    """, (level, start, end)):
        merge(result, decode(row[0]))

    return result


def store(db, level, start, summary):
    db.execute("""
        INSERT INTO recent_environment_summary
        VALUES (?, ?, ?)
        ON CONFLICT(resolution, bucket_start)
        DO UPDATE SET payload = excluded.payload
    """, (level, start, encode(summary)))


def update_environment(db, policy=None):
    policy = policy or load_policy()
    identity = policy_identity(policy)

    if db.in_transaction:
        raise RuntimeError("Unexpected transaction")

    db.execute("BEGIN IMMEDIATE")

    try:
        initialize(db)

        db.execute("""
            CREATE TABLE IF NOT EXISTS
                recent_environment_summary (
                resolution INTEGER NOT NULL,
                bucket_start INTEGER NOT NULL,
                payload TEXT NOT NULL
                    CHECK(json_valid(payload)),
                PRIMARY KEY(resolution, bucket_start)
            ) STRICT
        """)

        db.execute("""
            CREATE TABLE IF NOT EXISTS
                recent_environment_policy (
                id INTEGER PRIMARY KEY CHECK(id = 1),
                identity TEXT NOT NULL
            ) STRICT
        """)

        checkpoint = db.execute("""
            SELECT version, last_sample_id
            FROM recent_summary_checkpoint
            WHERE sensor = 'environment'
        """).fetchone()

        saved_policy = db.execute("""
            SELECT identity
            FROM recent_environment_policy
            WHERE id = 1
        """).fetchone()

        rebuild = (
            checkpoint is None
            or checkpoint[0] != VERSION
            or saved_policy is None
            or saved_policy[0] != identity
        )

        previous = 0 if rebuild else checkpoint[1]

        high = db.execute("""
            SELECT COALESCE(MAX(id), 0)
            FROM environment_samples
        """).fetchone()[0]

        if high < previous:
            raise RuntimeError("Environment source truncated")

        if rebuild:
            db.execute(
                "DELETE FROM recent_environment_summary"
            )

        minutes = [
            row[0] for row in db.execute("""
                SELECT DISTINCT timestamp_utc / 60 * 60
                FROM environment_samples
                WHERE id > ? AND id <= ?
                  AND time_quality = 'resolved'
                ORDER BY 1
            """, (previous, high))
        ]

        expression, parameters = sql_classification(policy)

        for start in minutes:
            result = empty()

            rows = db.execute("""
                SELECT timestamp_utc,
                       temperature_centi_f,
                       humidity_centi_pct,
            """ + expression + """
                FROM environment_samples
                WHERE timestamp_utc >= ?
                  AND timestamp_utc < ?
                  AND time_quality = 'resolved'
                ORDER BY timestamp_utc, id
            """, parameters + (start, start + 60))

            for timestamp, temperature, humidity, status in rows:
                result["counts"][status] += 1

                groups = (
                    "all",
                    "valid" if status == "valid"
                    else "suspect",
                )

                for group in groups:
                    stats = result["groups"][group]
                    stats["temperature"].add(
                        timestamp, temperature
                    )
                    stats["humidity"].add(
                        timestamp, humidity
                    )

            store(db, 60, start, result)

        hours = sorted({
            start // 3600 * 3600 for start in minutes
        })

        for start in hours:
            store(
                db, 3600, start,
                read_environment(
                    db, 60, start, start + 3600
                ),
            )

        days = sorted({
            start // 86400 * 86400 for start in hours
        })

        for start in days:
            store(
                db, 86400, start,
                read_environment(
                    db, 3600, start, start + 86400
                ),
            )

        db.execute("""
            INSERT INTO recent_summary_checkpoint
            VALUES ('environment', ?, ?)
            ON CONFLICT(sensor) DO UPDATE SET
                version = excluded.version,
                last_sample_id = excluded.last_sample_id
        """, (VERSION, high))

        db.execute("""
            INSERT INTO recent_environment_policy
            VALUES (1, ?)
            ON CONFLICT(id) DO UPDATE SET
                identity = excluded.identity
        """, (identity,))

        db.commit()

        return {
            "previous_id": previous,
            "last_id": high,
            "minutes": len(minutes),
            "hours": len(hours),
            "days": len(days),
            "rebuilt": rebuild,
        }

    except BaseException:
        db.rollback()
        raise


def environment_is_current(db, policy):
    tables = {
        row[0] for row in db.execute("""
            SELECT name FROM sqlite_master
            WHERE type = 'table'
        """)
    }

    if not {
        "recent_summary_checkpoint",
        "recent_environment_summary",
        "recent_environment_policy",
    }.issubset(tables):
        return False

    checkpoint = db.execute("""
        SELECT version, last_sample_id
        FROM recent_summary_checkpoint
        WHERE sensor = 'environment'
    """).fetchone()

    high = db.execute("""
        SELECT COALESCE(MAX(id), 0)
        FROM environment_samples
    """).fetchone()[0]

    identity = db.execute("""
        SELECT identity
        FROM recent_environment_policy
        WHERE id = 1
    """).fetchone()

    return (
        checkpoint is not None
        and tuple(checkpoint) == (VERSION, high)
        and identity is not None
        and identity[0] == policy_identity(policy)
    )


def merge_recent_environment(
    db, bucket, start, end, quality, policy,
    deadline, summaries_current,
):
    from monitor.summary.environment_reader import raw_segment
    from monitor.summary.query import check_deadline

    if not summaries_current:
        raw_segment(
            db, bucket, start, end,
            quality, policy, deadline
        )
        return

    position = start

    while position < end:
        check_deadline(deadline)

        level = next((
            size for size in LEVELS
            if position % size == 0
            and position + size <= end
        ), None)

        if level is None:
            stop = min(
                end, (position // 60 + 1) * 60
            )

            raw_segment(
                db, bucket, position, stop,
                quality, policy, deadline
            )

        else:
            stop = end // level * level

            for larger in LEVELS:
                if larger > level:
                    stop = min(
                        stop,
                        (position // larger + 1) * larger,
                    )

            result = read_environment(
                db, level, position, stop
            )

            for status in STATUSES:
                bucket[status] += result["counts"][status]

            for sensor in ("temperature", "humidity"):
                bucket[sensor].merge(
                    result["groups"][quality][sensor]
                )

        position = stop

    check_deadline(deadline)
