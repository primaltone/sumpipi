"""Persistent coverage derived from recent counter observations."""

import json
from monitor.db.counters import CounterSample
from monitor.db.reconstruction import CounterReconstructor
from monitor.db.recent_pump import (
    encode_state, decode_state, process_sample,
    water_sources, LateObservationError,
)

VERSION = 2

SCHEMA = (
    """CREATE TABLE IF NOT EXISTS recent_pump_coverage (
        id INTEGER PRIMARY KEY,
        start_epoch INTEGER NOT NULL,
        end_epoch INTEGER NOT NULL,
        CHECK(end_epoch > start_epoch)
    ) STRICT""",
    """CREATE INDEX IF NOT EXISTS idx_recent_coverage_start
        ON recent_pump_coverage(start_epoch)""",
    """CREATE TABLE IF NOT EXISTS recent_pump_coverage_exclusions (
        start_epoch INTEGER NOT NULL,
        end_epoch INTEGER NOT NULL,
        PRIMARY KEY (start_epoch, end_epoch),
        CHECK(end_epoch > start_epoch)
    ) STRICT""",
    """CREATE TABLE IF NOT EXISTS recent_coverage_checkpoint (
        id INTEGER PRIMARY KEY CHECK(id = 1),
        version INTEGER NOT NULL,
        last_sample_id INTEGER NOT NULL,
        state_json TEXT NOT NULL CHECK(json_valid(state_json)),
        previous_trusted INTEGER NOT NULL,
        open_interval_id INTEGER
    ) STRICT""",
)


def update_coverage(db, baseline, *, replay=False,
                    should_stop=None):
    """Update coverage atomically, without changing activity records."""
    if db.in_transaction:
        raise RuntimeError("Unexpected active transaction")

    should_stop = should_stop or (lambda: False)
    db.execute("BEGIN IMMEDIATE")

    try:
        for statement in SCHEMA:
            db.execute(statement)

        checkpoint = db.execute("""
            SELECT version, last_sample_id, state_json,
                   previous_trusted, open_interval_id
            FROM recent_coverage_checkpoint WHERE id=1
        """).fetchone()

        if checkpoint is not None and checkpoint[0] == 1:
            replay = True

        if replay or checkpoint is None:
            db.execute("DELETE FROM recent_pump_coverage_exclusions")
            db.execute("DELETE FROM recent_pump_coverage")
            engine = CounterReconstructor()
            engine.observe(baseline)
            last_id = 0
            previous_trusted = False
            open_id = None
        else:
            version, last_id, state, previous_trusted, open_id = checkpoint
            if version != VERSION:
                raise RuntimeError("Incompatible coverage checkpoint")
            engine = decode_state(state)

        sources = water_sources(db)
        high_id = last_id
        count = 0

        order = (
            "s.relative_path, w.source_offset"
            if replay else "w.id"
        )

        rows = db.execute(f"""
            SELECT w.*, s.relative_path
            FROM water_samples w
            JOIN source_files s ON s.id=w.source_file_id
            WHERE w.id > ?
            ORDER BY {order}
        """, (last_id,))

        for row in rows:
            if count % 1024 == 0 and should_stop():
                raise InterruptedError("Coverage update interrupted")

            sample = CounterSample.from_record(
                row,
                source_path=row["relative_path"],
                source_line=row["source_line"],
                source_offset=row["source_offset"],
            )

            previous = engine.previous
            result = process_sample(
                engine, sample, sources=sources
            )

            trusted = (
                row["time_quality"] == "resolved"
                and sample.timestamp_utc is not None
                and row["cycle_count"] is not None
                and row["runtime_ms"] is not None
                and not engine.suspended
                and engine.reset_anchor is None
            )

            continuous = (
                previous_trusted and trusted
                and result.kind.value in (
                    "unchanged", "single_cycle", "multiple_cycles"
                )
                and not result.flags.intersection({
                    "source_gap", "monitoring_gap",
                    "out_of_order", "unresolved_time",
                })
                and result.transition.elapsed_seconds is not None
                and (
                    result.transition.elapsed_seconds > 0
                    or (
                        result.transition.elapsed_seconds == 0
                        and result.kind.value == "unchanged"
                    )
                )
            )

            elapsed = result.transition.elapsed_seconds
            if elapsed is not None and (
                elapsed < 0 or (elapsed == 0 and not continuous
                                and result.kind.value != "unchanged")
            ):
                db.execute("""
                    INSERT OR IGNORE INTO recent_pump_coverage_exclusions
                    (start_epoch, end_epoch) VALUES (?, ?)
                """, (sample.timestamp_utc, previous.timestamp_utc + 1))

            if not continuous:
                open_id = None
            elif sample.timestamp_utc > previous.timestamp_utc:
                if open_id is None:
                    cursor = db.execute("""
                        INSERT INTO recent_pump_coverage
                        (start_epoch, end_epoch) VALUES (?, ?)
                    """, (
                        previous.timestamp_utc,
                        sample.timestamp_utc,
                    ))
                    open_id = cursor.lastrowid
                else:
                    cursor = db.execute("""
                        UPDATE recent_pump_coverage
                        SET end_epoch=?
                        WHERE id=? AND end_epoch=?
                    """, (
                        sample.timestamp_utc, open_id,
                        previous.timestamp_utc,
                    ))
                    if cursor.rowcount != 1:
                        raise RuntimeError(
                            "Coverage interval checkpoint mismatch"
                        )

            previous_trusted = trusted
            high_id = max(high_id, row["id"])
            count += 1

        db.execute("""
            INSERT INTO recent_coverage_checkpoint
            (id, version, last_sample_id, state_json,
             previous_trusted, open_interval_id)
            VALUES (1, ?, ?, ?, ?, ?)
            ON CONFLICT(id) DO UPDATE SET
                version=excluded.version,
                last_sample_id=excluded.last_sample_id,
                state_json=excluded.state_json,
                previous_trusted=excluded.previous_trusted,
                open_interval_id=excluded.open_interval_id
        """, (
            VERSION, high_id, encode_state(engine),
            int(previous_trusted), open_id,
        ))

        db.commit()
        return count

    except BaseException:
        db.rollback()
        raise


def update_with_recovery(db, baseline, *, should_stop=None):
    try:
        return update_coverage(
            db, baseline, should_stop=should_stop
        )
    except LateObservationError:
        return update_coverage(
            db, baseline, replay=True,
            should_stop=should_stop
        )
