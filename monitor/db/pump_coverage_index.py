"""Offline historical pump coverage index builder."""

import argparse
import json
import os
import sqlite3
import time
from pathlib import Path

from monitor.db.pump_coverage import (
    CoverageBuilder,
    Observation,
)


VERSION = "1.0.0"


def identity(path):
    stat = path.stat()
    return {
        "path": str(path.resolve()),
        "device": stat.st_dev,
        "inode": stat.st_ino,
        "size": stat.st_size,
        "mtime_ns": stat.st_mtime_ns,
    }


def build(source, destination):
    source = Path(source).resolve()
    destination = Path(destination).resolve()
    temporary = destination.with_name(
        destination.name + ".building"
    )

    if destination.exists() or temporary.exists():
        raise RuntimeError(
            "Refusing to overwrite an existing index"
        )

    if Path(str(source) + "-wal").exists():
        if Path(str(source) + "-wal").stat().st_size:
            raise RuntimeError("Source has a nonempty WAL")

    original = identity(source)
    started = time.monotonic()

    with sqlite3.connect(
        source.as_uri() + "?mode=ro",
        uri=True,
        timeout=3
    ) as archive:
        archive.execute("PRAGMA query_only=ON")

        run = archive.execute("""
            SELECT id, algorithm_version,
                   configuration_json, notes
            FROM reconstruction_runs
            WHERE status = 'complete'
            ORDER BY id DESC LIMIT 1
        """).fetchone()

        if run is None:
            raise RuntimeError(
                "No complete reconstruction run"
            )

        run_id, algorithm, configuration, notes = run
        config = json.loads(configuration)
        state = json.loads(notes)

        if (
            state.get("pending_reset") is not False
            or state.get("suspended") is not False
        ):
            raise RuntimeError(
                "Reconstruction state is unresolved"
            )

        gap = config["gap_seconds"]

        segments = archive.execute("""
            SELECT first_sample_id, last_sample_id, status
            FROM counter_segments
            WHERE run_id = ?
            ORDER BY first_sample_id
        """, (run_id,)).fetchall()

        discontinuities = {
            row[0] for row in archive.execute("""
                SELECT current_sample_id
                FROM counter_discontinuities
                WHERE run_id = ?
            """, (run_id,))
        }

        if not segments:
            raise RuntimeError("No counter segments")

        previous_end = 0

        for first, last, status in segments:
            if (
                last is None
                or first > last
                or first <= previous_end
            ):
                raise RuntimeError(
                    "Invalid reconstruction segment bounds"
                )
            previous_end = last

        print("Source:", original)
        print("Reconstruction run:", run_id)
        print("Algorithm:", algorithm)
        print("Gap threshold:", gap)
        print("Segments:", segments)
        print("Discontinuities:", len(discontinuities))

        with sqlite3.connect(temporary) as index:
            index.executescript("""
                CREATE TABLE metadata (
                    key TEXT PRIMARY KEY,
                    value TEXT NOT NULL
                );

                CREATE TABLE coverage_intervals (
                    id INTEGER PRIMARY KEY,
                    start_epoch INTEGER NOT NULL,
                    end_epoch INTEGER NOT NULL,
                    CHECK (end_epoch > start_epoch)
                );

                CREATE INDEX idx_coverage_start
                ON coverage_intervals(start_epoch);
            """)

            observations = 0
            trusted_observations = 0
            interval_count = 0
            covered_seconds = 0
            segment_number = 0
            builder = CoverageBuilder(gap)

            def save(interval):
                nonlocal interval_count, covered_seconds

                if interval is None:
                    return

                index.execute("""
                    INSERT INTO coverage_intervals(
                        start_epoch, end_epoch
                    ) VALUES (?, ?)
                """, (interval.start, interval.end))

                interval_count += 1
                covered_seconds += (
                    interval.end - interval.start
                )

            cursor = archive.execute("""
                SELECT id, timestamp_utc, time_quality,
                       cycle_count, runtime_ms
                FROM water_samples
                ORDER BY id
            """)

            for sample_id, epoch, quality, cycles, runtime in cursor:
                while (
                    segment_number < len(segments)
                    and sample_id > segments[segment_number][1]
                ):
                    save(builder.finish())
                    segment_number += 1

                trusted = False

                if segment_number < len(segments):
                    first, last, status = segments[segment_number]
                    trusted = (
                        first <= sample_id <= last
                        and status in ("initial", "confirmed")
                        and quality == "resolved"
                    )

                observation = Observation(
                    epoch,
                    cycles,
                    runtime,
                    trusted=trusted,
                    discontinuity=sample_id in discontinuities,
                )

                if builder.valid(observation):
                    trusted_observations += 1

                save(builder.feed(observation))
                observations += 1

                if observations % 1000000 == 0:
                    index.commit()
                    print(
                        "Progress:",
                        observations,
                        "observations;",
                        interval_count,
                        "intervals;",
                        round(time.monotonic() - started, 1),
                        "seconds",
                        flush=True
                    )

            save(builder.finish())

            if observations != state.get("observations"):
                raise RuntimeError(
                    "Observation count differs from reconstruction"
                )

            if interval_count == 0:
                raise RuntimeError("No coverage intervals")

            if identity(source) != original:
                raise RuntimeError(
                    "Source database changed during build"
                )

            metadata = {
                "coverage_version": VERSION,
                "source_identity": original,
                "reconstruction_run_id": run_id,
                "reconstruction_algorithm": algorithm,
                "reconstruction_configuration": config,
                "observations": observations,
                "trusted_observations": trusted_observations,
                "interval_count": interval_count,
                "summed_interval_seconds": covered_seconds,
                "complete": True,
            }

            index.executemany(
                "INSERT INTO metadata VALUES (?, ?)",
                [
                    (key, json.dumps(value))
                    for key, value in metadata.items()
                ]
            )

            index.commit()

            integrity = index.execute(
                "PRAGMA integrity_check"
            ).fetchone()[0]

            if integrity != "ok":
                raise RuntimeError(integrity)

            print("Integrity:", integrity)
            print(json.dumps(metadata, indent=2))

    if identity(source) != original:
        raise RuntimeError("Source changed before publication")

    os.link(temporary, destination)
    temporary.unlink()

    print("Published:", destination)
    print("Index bytes:", destination.stat().st_size)
    print("Elapsed seconds:", round(
        time.monotonic() - started, 2
    ))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True)
    parser.add_argument("--destination", required=True)
    args = parser.parse_args()
    build(args.source, args.destination)
