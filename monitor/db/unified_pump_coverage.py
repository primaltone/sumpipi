"""Read-only historical and recent pump coverage evaluation."""

import json
from functools import lru_cache
import sqlite3
from bisect import bisect_right
from contextlib import closing
from pathlib import Path

from monitor.db.pump_coverage_index import identity
from monitor.db.pump_coverage_reader import (
    normalize_coverage,
    evaluate_coverage,
)
from monitor.db.recent_pump import decode_state
from monitor.db.recent_pump_coverage import VERSION as RECENT_VERSION

CUTOFF = 1796101200


def readonly(path):
    path = Path(path).resolve(strict=True)
    db = sqlite3.connect(
        path.as_uri() + "?mode=ro",
        uri=True, timeout=3
    )
    db.execute("PRAGMA query_only=ON")
    return db


def historical_coverage(source, index):
    """Cache immutable coverage, invalidating on file identity changes."""
    source = Path(source).resolve(strict=True)
    index = Path(index).resolve(strict=True)

    for path in (source, index):
        wal = Path(str(path) + "-wal")
        if wal.exists() and wal.stat().st_size:
            raise RuntimeError("Coverage source has a WAL")

    source_key = json.dumps(identity(source), sort_keys=True)
    index_key = json.dumps(identity(index), sort_keys=True)

    return list(_cached_historical_coverage(
        source, index, source_key, index_key
    ))


@lru_cache(maxsize=2)
def _cached_historical_coverage(
    source, index, source_key, index_key
):
    result = _load_historical_coverage(source, index)

    if json.dumps(identity(source), sort_keys=True) != source_key:
        raise RuntimeError("Historical source changed during load")

    if json.dumps(identity(index), sort_keys=True) != index_key:
        raise RuntimeError("Coverage index changed during load")

    return tuple(result)


def rejected_water_spans(db):
    """Find potentially ambiguous time between observations around rejects."""
    rows = db.execute("""
        SELECT (
            SELECT w.timestamp_utc FROM water_samples AS w
            WHERE w.source_file_id = e.source_file_id
              AND w.source_offset < e.source_offset
            ORDER BY w.source_offset DESC LIMIT 1
        ), (
            SELECT w.timestamp_utc FROM water_samples AS w
            WHERE w.source_file_id = e.source_file_id
              AND w.source_offset > e.source_offset
            ORDER BY w.source_offset LIMIT 1
        )
        FROM import_errors AS e
        JOIN source_files AS s ON s.id = e.source_file_id
        WHERE s.sensor_type = 'water'
    """)
    for previous, current in rows:
        if previous is not None and current is not None:
            yield min(previous, current), max(previous, current) + 1


def _load_historical_coverage(source, index):
    source = Path(source)
    original = identity(source)

    wal = Path(str(source) + "-wal")
    if wal.exists() and wal.stat().st_size:
        raise RuntimeError("Historical archive has a WAL")

    with closing(readonly(index)) as db:
        metadata = {
            key: json.loads(value)
            for key, value in db.execute(
                "SELECT key,value FROM metadata"
            )
        }

        if (
            metadata["complete"] is not True
            or metadata["coverage_version"] != "1.0.0"
            or metadata["source_identity"] != original
        ):
            raise RuntimeError("Invalid historical coverage index")

        intervals = db.execute("""
            SELECT start_epoch,end_epoch
            FROM coverage_intervals
            ORDER BY start_epoch,end_epoch,id
        """).fetchall()

        if len(intervals) != metadata["interval_count"]:
            raise RuntimeError("Coverage interval count mismatch")

        if sum(b-a for a,b in intervals) != (
            metadata["summed_interval_seconds"]
        ):
            raise RuntimeError("Coverage duration mismatch")

        if any(b >= CUTOFF for a,b in intervals):
            raise RuntimeError("Historical coverage exceeds cutoff")

    exclusions = []

    with closing(readonly(source)) as db:
        run = db.execute("""
            SELECT id,notes
            FROM reconstruction_runs
            WHERE status='complete'
            ORDER BY id DESC LIMIT 1
        """).fetchone()

        if (
            run is None
            or run[0] != metadata["reconstruction_run_id"]
        ):
            raise RuntimeError("Reconstruction run mismatch")

        notes = json.loads(run[1])

        if (
            notes.get("pending_reset") is not False
            or notes.get("suspended") is not False
        ):
            raise RuntimeError("Unresolved historical reconstruction")

        exclusions.extend(rejected_water_spans(db))

        for first,last in db.execute("""
            SELECT first_sample_id,last_sample_id
            FROM counter_segments
            WHERE run_id=?
              AND status NOT IN ('initial','confirmed')
        """, (run[0],)):
            low,high = db.execute("""
                SELECT MIN(timestamp_utc),MAX(timestamp_utc)
                FROM water_samples
                WHERE id BETWEEN ? AND ?
            """, (first,last)).fetchone()

            if low is not None:
                exclusions.append((low,high+1))

    if identity(source) != original:
        raise RuntimeError("Historical archive changed")

    return normalize_coverage(intervals, exclusions)


def recent_coverage(db):
    """Read coverage and reconstruction state in one snapshot."""
    if db.in_transaction:
        raise RuntimeError("Unexpected active transaction")

    db.execute("BEGIN")

    try:
        checkpoint = db.execute("""
            SELECT version,last_sample_id,state_json
            FROM recent_coverage_checkpoint WHERE id=1
        """).fetchone()

        reconstruction = db.execute("""
            SELECT last_sample_id,state_json
            FROM recent_pump_checkpoint WHERE id=1
        """).fetchone()

        latest = db.execute(
            "SELECT COALESCE(MAX(id),0) FROM water_samples"
        ).fetchone()[0]

        if checkpoint is None or reconstruction is None:
            raise RuntimeError("Coverage checkpoint missing")

        version,last_id,state = checkpoint

        if (
            version != RECENT_VERSION
            or last_id != latest
            or reconstruction[0] != latest
        ):
            raise RuntimeError("Coverage checkpoint stale")

        engine = decode_state(state)
        activity_engine = decode_state(reconstruction[1])

        if (
            engine.previous != activity_engine.previous
            or engine.suspended != activity_engine.suspended
            or engine.reset_anchor != activity_engine.reset_anchor
        ):
            raise RuntimeError("Coverage reconstruction mismatch")

        if engine.suspended or engine.reset_anchor is not None:
            raise RuntimeError("Recent reconstruction unresolved")

        if engine.previous is None:
            return []

        intervals = db.execute("""
            SELECT start_epoch,end_epoch
            FROM recent_pump_coverage
            ORDER BY start_epoch,end_epoch,id
        """).fetchall()

        exclusions = db.execute("""
            SELECT start_epoch,end_epoch
            FROM recent_pump_coverage_exclusions
        """).fetchall()
        intervals = normalize_coverage(intervals, exclusions)
        if any(
            a < CUTOFF
            or b > engine.previous.timestamp_utc
            for a,b in intervals
        ):
            raise RuntimeError("Invalid recent coverage boundary")
        return intervals

    finally:
        db.rollback()


class CoverageReader:
    """Efficient evaluation of normalized coverage intervals."""

    def __init__(self, intervals):
        self.intervals = tuple(intervals)
        previous = None

        for start,end in self.intervals:
            if end <= start or (
                previous is not None and start < previous
            ):
                raise ValueError("Invalid normalized intervals")
            previous = end

        self.ends = tuple(b for a,b in self.intervals)

    def evaluate(self, start, end):
        if end <= start:
            raise ValueError("Invalid requested range")

        index = bisect_right(self.ends, start)
        selected = []

        while index < len(self.intervals):
            left,right = self.intervals[index]

            if left >= end:
                break

            selected.append((left,right))
            index += 1

        return evaluate_coverage(selected, start, end)


def combine_coverage(historical, recent):
    """Keep the archive/recent boundary conservative.

    No continuity is invented between independently constructed
    indexes.
    """
    if any(b >= CUTOFF for a,b in historical):
        raise ValueError("Historical cutoff violation")

    if any(a < CUTOFF for a,b in recent):
        raise ValueError("Recent cutoff violation")

    return CoverageReader(
        list(historical) + list(recent)
    )
