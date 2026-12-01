"""Persist reconstructed pump activity in SQLite."""

from dataclasses import asdict, dataclass
import json
from time import monotonic

from monitor.db.counters import (
    CounterSample,
    TransitionConfig,
)

from monitor.db.reconstruction import (
    CounterReconstructor,
    ReconstructionKind,
)


from monitor.db.resolutions import (
    verify_resolution,
    persist_resolution,
    ResolutionError,
)

from monitor.db.discovery import DEFAULT_LOG_ROOT


ALGORITHM_VERSION = "1.2.0"
INT64_MAX = (1 << 63) - 1


@dataclass(frozen=True, slots=True)
class RunResult:
    run_id: int
    status: str
    observations: int
    segments: int
    activity_records: int
    discontinuities: int
    accepted_cycles: int
    accepted_runtime_ms: int
    provisional_cycles: int
    provisional_runtime_ms: int
    elapsed_seconds: float


def encode_flags(flags):
    return json.dumps(
        sorted(flags),
        separators=(",", ":")
    )


def discontinuity_kind(result):

    if result.kind == ReconstructionKind.RESET:
        return "reset"

    if result.kind == ReconstructionKind.RESTORATION:
        return "restoration"

    mapping = (
        ("inconsistent_counters", "inconsistent"),
        ("nonzero_counter_decrease", "nonzero_decrease"),
        ("nested_reset", "nested_reset"),
        ("possible_counter_restoration", "possible_restoration"),
        ("ambiguous_restoration", "possible_restoration"),
    )

    for flag, kind in mapping:
        if flag in result.flags:
            return kind

    return "other"


def source_gap(previous, current, source_positions):

    if previous is None:
        return False

    if previous["source_file_id"] == current["source_file_id"]:

        return (
            current["source_line"]
            != previous["source_line"] + 1
        )

    previous_position = source_positions[
        previous["source_file_id"]
    ]

    current_position = source_positions[
        current["source_file_id"]
    ]

    return (
        current_position != previous_position + 1
        or previous["source_line"] != previous["imported_lines"]
        or current["source_line"] != 1
    )


def iter_water_observations(db, source_rows):
    """Stream complete water sources in original source order."""

    for source in source_rows:

        if source["import_status"] != "complete":
            continue

        cursor = db.execute("""
            SELECT
                w.*,
                s.relative_path,
                s.imported_lines
            FROM water_samples AS w
            JOIN source_files AS s
                ON s.id = w.source_file_id
            WHERE w.source_file_id = ?
            ORDER BY w.source_offset
        """, (source["id"],))

        try:
            yield from cursor
        finally:
            cursor.close()


def reconstruct_database(
    db,
    *,
    config=None,
    resolutions=None,
    log_root=DEFAULT_LOG_ROOT,
    fast_path=True,
    progress=None,
    progress_seconds=60
):

    if db.in_transaction:
        raise RuntimeError(
            "Reconstruction requires transaction ownership"
        )

    config = config or TransitionConfig()
    engine = CounterReconstructor(config)

    resolutions = dict(resolutions or {})
    applied_resolutions = set()

    if progress_seconds <= 0:
        raise ValueError("Invalid progress interval")

    started = monotonic()
    last_report = started
    expected_observations = 0

    observations = 0
    activity_records = 0
    discontinuities = 0

    accepted_cycles = 0
    accepted_runtime_ms = 0
    provisional_cycles = 0
    provisional_runtime_ms = 0

    previous = None
    segment_id = None
    segment_number = 0

    def report(phase, *, force=False):
        nonlocal last_report

        if progress is None:
            return

        now = monotonic()

        if not force and now - last_report < progress_seconds:
            return

        elapsed = now - started
        rate = observations / elapsed if elapsed > 0 else 0

        remaining = max(
            0, expected_observations - observations
        )

        progress({
            "phase": phase,
            "observations": observations,
            "expected_observations": expected_observations,
            "percent": (
                100 * observations / expected_observations
                if expected_observations else None
            ),
            "observations_per_second": rate,
            "elapsed_seconds": elapsed,
            "eta_seconds": (
                remaining / rate if rate > 0 else None
            ),
            "accepted_cycles": accepted_cycles,
            "accepted_runtime_ms": accepted_runtime_ms,
            "provisional_cycles": provisional_cycles,
            "provisional_runtime_ms": provisional_runtime_ms,
            "activity_records": activity_records,
            "discontinuities": discontinuities,
            "segments": segment_number,
        })

        last_report = now

    db.execute("BEGIN IMMEDIATE")

    try:

        source_rows = db.execute("""
            SELECT id, import_status
            FROM source_files
            WHERE sensor_type = 'water'
            ORDER BY log_date, relative_path
        """).fetchall()

        expected_observations = db.execute("""
            SELECT COALESCE(SUM(valid_records), 0)
            FROM source_files
            WHERE sensor_type = 'water'
              AND import_status = 'complete'
        """).fetchone()[0]

        report("scanning", force=True)

        source_positions = {
            row["id"]: position
            for position, row in enumerate(source_rows)
        }

        cursor = db.execute("""
            INSERT INTO reconstruction_runs (
                algorithm_version,
                configuration_json
            )
            VALUES (?, ?)
        """, (
            ALGORITHM_VERSION,
            json.dumps({
                **asdict(config),
                "fast_path": fast_path,
                "resolutions": [
                    resolutions[key]
                    for key in sorted(resolutions)
                ]
            }, sort_keys=True)
        ))

        run_id = cursor.lastrowid

        rows = iter_water_observations(db, source_rows)

        for row in rows:

            if progress is not None:
                if observations % 4096 == 0:
                    report("scanning")

            observations += 1

            sample = CounterSample.from_record(
                row,
                source_path=row["relative_path"],
                source_line=row["source_line"],
                source_offset=row["source_offset"]
            )

            # Unchanged observations do not alter
            # reconstruction totals, segment identity,
            # suspension state or pending reset state.
            #
            # Retain validation and the immediate
            # predecessor. Never bypass explicit
            # historical resolution processing.

            if (
                fast_path
                and engine.previous is not None
                and sample.cycles == engine.previous.cycles
                and sample.runtime_ms == engine.previous.runtime_ms
                and (
                    row["relative_path"],
                    row["source_offset"]
                ) not in resolutions
            ):
                engine.previous = sample
                previous = row
                continue

            result = engine.observe(
                sample,
                source_gap=source_gap(
                    previous,
                    row,
                    source_positions
                )
            )

            kind = result.kind

            resolution_key = (
                row["relative_path"],
                row["source_offset"]
            )

            resolution = resolutions.get(
                resolution_key
            )

            if resolution is not None:

                if kind != ReconstructionKind.RESET:
                    raise ResolutionError(
                        "Resolution does not match a reset"
                    )

                verify_resolution(
                    resolution,
                    previous,
                    row,
                    log_root=log_root
                )

            if result.segment_id != segment_number:

                if segment_id is not None:

                    if kind == ReconstructionKind.RESTORATION:

                        db.execute("""
                            UPDATE counter_segments
                            SET status = 'restored'
                            WHERE id = ?
                        """, (segment_id,))

                    db.execute("""
                        UPDATE counter_segments
                        SET last_sample_id = ?
                        WHERE id = ?
                    """, (
                        previous["id"],
                        segment_id
                    ))

                segment_number = result.segment_id

                status = {
                    ReconstructionKind.BASELINE: "initial",
                    ReconstructionKind.RESET: "pending",
                    ReconstructionKind.RESTORATION: "restored",
                }[kind]

                cursor = db.execute("""
                    INSERT INTO counter_segments (
                        run_id,
                        segment_number,
                        first_sample_id,
                        status
                    )
                    VALUES (?, ?, ?, ?)
                """, (
                    run_id,
                    segment_number,
                    row["id"],
                    status
                ))

                segment_id = cursor.lastrowid

            if kind in (
                ReconstructionKind.RESET,
                ReconstructionKind.RESTORATION,
                ReconstructionKind.REVIEW_REQUIRED
            ):

                discontinuity_cursor = db.execute("""
                    INSERT INTO counter_discontinuities (
                        run_id,
                        segment_id,
                        previous_sample_id,
                        current_sample_id,
                        kind,
                        flags_json
                    )
                    VALUES (?, ?, ?, ?, ?, ?)
                """, (
                    run_id,
                    segment_id,
                    previous["id"],
                    row["id"],
                    discontinuity_kind(result),
                    encode_flags(result.flags)
                ))

                discontinuities += 1

                if resolution is not None:

                    resolution_id = persist_resolution(
                        db,
                        resolution,
                        row
                    )

                    confirmation = (
                        engine.confirm_permanent_reset(
                            reason=resolution["reason"]
                        )
                    )

                    if (
                        confirmation.kind
                        != ReconstructionKind.RESET_CONFIRMED
                    ):
                        raise ResolutionError(
                            "Reset confirmation failed"
                        )

                    db.execute("""
                        UPDATE counter_segments
                        SET status = 'confirmed'
                        WHERE id = ?
                    """, (segment_id,))

                    db.execute("""
                        INSERT INTO applied_counter_resolutions (
                            run_id,
                            resolution_id,
                            discontinuity_id
                        )
                        VALUES (?, ?, ?)
                    """, (
                        run_id,
                        resolution_id,
                        discontinuity_cursor.lastrowid
                    ))

                    applied_resolutions.add(
                        resolution_key
                    )

                if kind == ReconstructionKind.REVIEW_REQUIRED:

                    db.execute("""
                        UPDATE counter_segments
                        SET status = 'unresolved'
                        WHERE id = ?
                    """, (segment_id,))

            if result.added_cycles:

                cycles = result.added_cycles
                runtime = result.added_runtime_ms

                if cycles > INT64_MAX or runtime > INT64_MAX:
                    raise OverflowError(
                        "Activity exceeds SQLite integer range"
                    )

                provisional = (
                    "post_reset_activity_candidate"
                    in result.flags
                )

                status = (
                    "provisional"
                    if provisional
                    else "accepted"
                )

                db.execute("""
                    INSERT INTO pump_activity (
                        run_id,
                        segment_id,
                        previous_sample_id,
                        current_sample_id,
                        cycle_count,
                        runtime_ms,
                        status,
                        flags_json
                    )
                    VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                """, (
                    run_id,
                    segment_id,
                    previous["id"],
                    row["id"],
                    cycles,
                    runtime,
                    status,
                    encode_flags(result.flags)
                ))

                activity_records += 1

                if provisional:
                    provisional_cycles += cycles
                    provisional_runtime_ms += runtime

                else:
                    accepted_cycles += cycles
                    accepted_runtime_ms += runtime

            previous = row

        if segment_id is not None:

            db.execute("""
                UPDATE counter_segments
                SET last_sample_id = ?
                WHERE id = ?
            """, (
                previous["id"],
                segment_id
            ))

        unapplied = (
            set(resolutions) - applied_resolutions
        )

        complete_paths = {
            row[0] for row in db.execute(
                "SELECT relative_path FROM source_files "
                "WHERE import_status = 'complete'"
            )
        }

        for key in unapplied:

            if key[0] in complete_paths:
                raise ResolutionError(
                    f"Resolution not found in complete source: {key}"
                )

        partial = (
            bool(unapplied)
            or
            observations == 0
            or engine.suspended
            or engine.reset_anchor is not None
            or any(
                row["import_status"] != "complete"
                for row in source_rows
            )
        )

        status = "partial" if partial else "complete"

        notes = json.dumps({
            "observations": observations,
            "suspended": engine.suspended,
            "pending_reset": engine.reset_anchor is not None,
            "registered_water_sources": len(source_rows),
            "complete_water_sources": sum(
                row["import_status"] == "complete"
                for row in source_rows
            ),
            "initial_baseline_excluded": True,
            "applied_resolutions": len(applied_resolutions),
            "deferred_resolutions": len(unapplied),
        }, sort_keys=True)

        db.execute("""
            UPDATE reconstruction_runs
            SET status = ?,
                completed_at = CURRENT_TIMESTAMP,
                notes = ?
            WHERE id = ?
        """, (
            status,
            notes,
            run_id
        ))

        assert (
            accepted_cycles + provisional_cycles
            == engine.total_cycles
        )

        assert (
            accepted_runtime_ms + provisional_runtime_ms
            == engine.total_runtime_ms
        )

        if observations != expected_observations:
            raise RuntimeError(
                "Water observation count does not match "
                "the source registry"
            )

        report("committing", force=True)

        db.commit()

    except BaseException:
        db.rollback()
        raise

    return RunResult(
        run_id=run_id,
        status=status,
        observations=observations,
        segments=segment_number,
        activity_records=activity_records,
        discontinuities=discontinuities,
        accepted_cycles=accepted_cycles,
        accepted_runtime_ms=accepted_runtime_ms,
        provisional_cycles=provisional_cycles,
        provisional_runtime_ms=provisional_runtime_ms,
        elapsed_seconds=monotonic() - started
    )
