"""Persistent incremental pump counter reconstruction."""

import json
from dataclasses import asdict
from datetime import date
from contextlib import closing

from monitor.db.initialize import connect_database

from monitor.db.counters import CounterSample
from monitor.db.reconstruction import CounterReconstructor
from monitor.db.activity_writer import ALGORITHM_VERSION


STATE_VERSION = 1

SCHEMA = (
    """
    CREATE TABLE IF NOT EXISTS recent_pump_checkpoint (
        id INTEGER PRIMARY KEY CHECK (id = 1),
        last_sample_id INTEGER NOT NULL,
        state_json TEXT NOT NULL CHECK (json_valid(state_json)),
        updated_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP
    ) STRICT
    """,
    """
    CREATE TABLE IF NOT EXISTS recent_pump_activity (
        sample_id INTEGER PRIMARY KEY
            REFERENCES water_samples(id),
        completion_epoch INTEGER,
        time_quality TEXT NOT NULL,
        cycle_count INTEGER NOT NULL CHECK (cycle_count > 0),
        runtime_ms INTEGER NOT NULL CHECK (runtime_ms > 0),
        status TEXT NOT NULL
            CHECK (status IN ('accepted', 'provisional')),
        flags_json TEXT NOT NULL CHECK (json_valid(flags_json))
    ) STRICT
    """,
    """
    CREATE INDEX IF NOT EXISTS idx_recent_pump_range
    ON recent_pump_activity (
        status, time_quality, completion_epoch
    )
    """,
)


def encode_state(engine):
    return json.dumps({
        "state_version": STATE_VERSION,
        "algorithm_version": ALGORITHM_VERSION,
        "configuration": asdict(engine.config),
        "previous": (
            asdict(engine.previous)
            if engine.previous is not None else None
        ),
        "segment_id": engine.segment_id,
        "total_cycles": engine.total_cycles,
        "total_runtime_ms": engine.total_runtime_ms,
        "suspended": engine.suspended,
        "reset_anchor": engine.reset_anchor,
        "post_reset_activity": engine.post_reset_activity,
    }, sort_keys=True)


def decode_state(encoded):
    state = json.loads(encoded)
    engine = CounterReconstructor()

    if (
        state["state_version"] != STATE_VERSION
        or state["algorithm_version"] != ALGORITHM_VERSION
        or state["configuration"] != asdict(engine.config)
    ):
        raise RuntimeError("Incompatible reconstruction checkpoint")

    if state["previous"] is not None:
        engine.previous = CounterSample(**state["previous"])

    for field in (
        "segment_id",
        "total_cycles",
        "total_runtime_ms",
        "suspended",
        "post_reset_activity",
    ):
        setattr(engine, field, state[field])

    anchor = state["reset_anchor"]
    engine.reset_anchor = (
        tuple(anchor) if anchor is not None else None
    )

    return engine


def source_key(sample):
    return sample.source_path, sample.source_offset


class LateObservationError(RuntimeError):
    pass


def process_sample(engine, sample, *, sources=None):
    previous = engine.previous

    if previous is not None:
        if source_key(sample) <= source_key(previous):
            raise LateObservationError(
                "Late or out-of-order source observation; "
                "reconstruction requires ordered replay"
            )

        if sample.source_path == previous.source_path:
            gap = sample.source_line != previous.source_line + 1
        else:
            gap = sample.source_line != 1

            previous_day = date.fromisoformat(
                previous.source_path.split("/")[0]
            )
            current_day = date.fromisoformat(
                sample.source_path.split("/")[0]
            )

            gap = gap or (
                (current_day - previous_day).days != 1
            )

            if sources is not None:
                previous_lines = sources.get(
                    previous.source_path
                )

                if previous_lines is not None:
                    gap = gap or (
                        previous.source_line != previous_lines
                    )

                gap = gap or any(
                    previous.source_path < path < sample.source_path
                    for path in sources
                )
    else:
        gap = False

    return engine.observe(sample, source_gap=gap)


def reconstruct_recent(
    db, baseline, *, batch_size=20000, should_stop=None
):
    """Process new observations with atomic checkpoint updates."""

    if db.in_transaction:
        raise RuntimeError("Unexpected active transaction")

    if type(batch_size) is not int or batch_size <= 0:
        raise ValueError("Invalid batch size")

    should_stop = should_stop or (lambda: False)
    processed = 0

    with db:
        for statement in SCHEMA:
            db.execute(statement)

    while not should_stop():

        db.execute("BEGIN IMMEDIATE")

        try:
            checkpoint = db.execute("""
                SELECT last_sample_id, state_json
                FROM recent_pump_checkpoint
                WHERE id = 1
            """).fetchone()

            if checkpoint is None:
                engine = CounterReconstructor()
                engine.observe(baseline)
                last_id = 0
            else:
                last_id = checkpoint[0]
                engine = decode_state(checkpoint[1])

            rows = db.execute("""
                SELECT w.*, s.relative_path
                FROM water_samples w
                JOIN source_files s
                  ON s.id = w.source_file_id
                WHERE w.id > ?
                ORDER BY w.id
                LIMIT ?
            """, (last_id, batch_size)).fetchall()

            sources = water_sources(db)

            for row in rows:
                sample = CounterSample.from_record(
                    row,
                    source_path=row["relative_path"],
                    source_line=row["source_line"],
                    source_offset=row["source_offset"],
                )

                result = process_sample(
                    engine, sample, sources=sources
                )

                if result.added_cycles:
                    status = (
                        "provisional"
                        if "post_reset_activity_candidate"
                           in result.flags
                        else "accepted"
                    )

                    db.execute("""
                        INSERT INTO recent_pump_activity (
                            sample_id,
                            completion_epoch,
                            time_quality,
                            cycle_count,
                            runtime_ms,
                            status,
                            flags_json
                        ) VALUES (?, ?, ?, ?, ?, ?, ?)
                    """, (
                        row["id"],
                        row["timestamp_utc"],
                        row["time_quality"],
                        result.added_cycles,
                        result.added_runtime_ms,
                        status,
                        json.dumps(sorted(result.flags)),
                    ))

                last_id = row["id"]

            db.execute("""
                INSERT INTO recent_pump_checkpoint (
                    id, last_sample_id, state_json
                ) VALUES (1, ?, ?)
                ON CONFLICT(id) DO UPDATE SET
                    last_sample_id = excluded.last_sample_id,
                    state_json = excluded.state_json,
                    updated_at = CURRENT_TIMESTAMP
            """, (last_id, encode_state(engine)))

            db.commit()

        except BaseException:
            db.rollback()
            raise

        processed += len(rows)

        if len(rows) < batch_size:
            break

    return processed


def water_sources(db):
    return dict(db.execute("""
        SELECT relative_path, imported_lines
        FROM source_files
        WHERE sensor_type = 'water'
    """).fetchall())


def historical_baseline(database):
    """Read the validated historical/recent boundary."""
    with closing(connect_database(
        database, readonly=True
    )) as db:
        row = db.execute("""
            SELECT w.*, s.relative_path
            FROM water_samples w
            JOIN source_files s
              ON s.id = w.source_file_id
            WHERE w.timestamp_utc = 1796101199
              AND w.time_quality = 'resolved'
            ORDER BY w.id DESC
            LIMIT 1
        """).fetchone()

        if row is None:
            raise RuntimeError(
                "Historical pump baseline missing"
            )

        return CounterSample.from_record(
            row,
            source_path=row["relative_path"],
            source_line=row["source_line"],
            source_offset=row["source_offset"],
        )


def replay_recent(db, baseline, *, should_stop=None):
    """Atomically replace reconstruction in source order."""
    if db.in_transaction:
        raise RuntimeError("Unexpected active transaction")

    should_stop = should_stop or (lambda: False)

    db.execute("BEGIN IMMEDIATE")

    try:
        for statement in SCHEMA:
            db.execute(statement)

        db.execute("DELETE FROM recent_pump_activity")

        engine = CounterReconstructor()
        engine.observe(baseline)

        sources = water_sources(db)
        count = 0
        high_id = 0

        rows = db.execute("""
            SELECT w.*, s.relative_path
            FROM water_samples w
            JOIN source_files s
              ON s.id = w.source_file_id
            ORDER BY s.relative_path, w.source_offset
        """)

        for row in rows:
            if count % 1024 == 0 and should_stop():
                raise InterruptedError(
                    "Ordered replay interrupted"
                )

            sample = CounterSample.from_record(
                row,
                source_path=row["relative_path"],
                source_line=row["source_line"],
                source_offset=row["source_offset"],
            )

            result = process_sample(
                engine, sample, sources=sources
            )

            if result.added_cycles:
                status = (
                    "provisional"
                    if "post_reset_activity_candidate"
                       in result.flags
                    else "accepted"
                )

                db.execute("""
                    INSERT INTO recent_pump_activity (
                        sample_id, completion_epoch,
                        time_quality, cycle_count,
                        runtime_ms, status, flags_json
                    ) VALUES (?, ?, ?, ?, ?, ?, ?)
                """, (
                    row["id"],
                    row["timestamp_utc"],
                    row["time_quality"],
                    result.added_cycles,
                    result.added_runtime_ms,
                    status,
                    json.dumps(sorted(result.flags)),
                ))

            high_id = max(high_id, row["id"])
            count += 1

        db.execute("""
            INSERT INTO recent_pump_checkpoint (
                id, last_sample_id, state_json
            ) VALUES (1, ?, ?)
            ON CONFLICT(id) DO UPDATE SET
                last_sample_id = excluded.last_sample_id,
                state_json = excluded.state_json,
                updated_at = CURRENT_TIMESTAMP
        """, (high_id, encode_state(engine)))

        db.commit()
        return count

    except BaseException:
        db.rollback()
        raise


def reconstruct_with_recovery(
    db, baseline, *, should_stop=None
):
    try:
        return reconstruct_recent(
            db, baseline, should_stop=should_stop
        )

    except LateObservationError:
        print(
            "Late observation detected: ordered replay",
            flush=True
        )

        return replay_recent(
            db, baseline, should_stop=should_stop
        )
