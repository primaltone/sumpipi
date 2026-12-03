"""Recurring ingestion of recent SumpPi sensor logs."""

import argparse
import signal
from contextlib import closing
from pathlib import Path
from time import monotonic

from monitor.db.discovery import discover_files
from monitor.db.initialize import connect_database
from monitor.db.import_cli import import_lock
from monitor.db.incremental import (
    import_incremental,
    initialize_incremental,
)
from monitor.db.sources import SourceChangedError
from monitor.summary.recent import update_water
from monitor.summary.recent_environment import update_environment
from monitor.db.recent_pump import (
    historical_baseline,
    reconstruct_with_recovery,
)


def ingest_recent(
    db, root, first_date, *,
    today=None, should_stop=None
):
    should_stop = should_stop or (lambda: False)

    initialize_incremental(db)

    sources = discover_files(
        root,
        first_date=first_date,
        include_today=True,
        today=today,
    )

    registry = {
        row[0]: tuple(row[1:])
        for row in db.execute("""
            SELECT s.relative_path,
                   s.import_status,
                   s.size_bytes,
                   s.mtime_ns,
                   i.source_id
            FROM source_files s
            LEFT JOIN incremental_sources i
                ON i.source_id = s.id
        """)
    }

    total = 0
    failures = []
    discovered = {s.relative_path for s in sources}

    for relative in registry:
        if (
            relative.split("/")[0] >= first_date
            and relative not in discovered
        ):
            failures.append(
                f"Registered source missing: {relative}"
            )

    for source in sources:
        if should_stop():
            break

        relative = source.relative_path
        previous = registry.get(relative)

        try:
            if previous is not None:
                status, size, mtime, incremental = previous

                if incremental is None:
                    if (
                        status != "complete"
                        or size != source.size_bytes
                        or mtime != source.mtime_ns
                    ):
                        raise SourceChangedError(
                            "Historical source changed"
                        )
                    continue

                if (
                    status == "complete"
                    and size == source.size_bytes
                    and mtime == source.mtime_ns
                ):
                    # Check identity even on unchanged files.
                    identity = db.execute("""
                        SELECT i.device, i.inode
                        FROM incremental_sources i
                        JOIN source_files s
                            ON s.id = i.source_id
                        WHERE s.relative_path = ?
                    """, (relative,)).fetchone()

                    if tuple(identity) == (
                        source.device, source.inode
                    ):
                        continue

            count = import_incremental(
                db, root, relative,
                source.sensor_type,
                batch_size=20000,
                should_stop=should_stop,
            )

            total += count

            if count:
                print(
                    f"{relative}: {count} new records",
                    flush=True
                )

        except (OSError, ValueError, SourceChangedError) as exc:
            failures.append(f"{relative}: {exc}")

    if failures:
        raise RuntimeError("; ".join(failures))

    return total


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--database", required=True, type=Path
    )
    parser.add_argument(
        "--log-root", required=True, type=Path
    )
    parser.add_argument("--first-date", required=True)

    args = parser.parse_args()
    database = args.database.resolve(strict=True)

    historical = Path.home() / "data" / "sumppi.db"
    recent = Path.home() / "data" / "sumppi-recent.db"

    if database.samefile(historical):
        raise RuntimeError(
            "Refusing to modify frozen historical database"
        )

    production_recent = (
        recent.exists() and database.samefile(recent)
    )

    if production_recent and args.first_date != "2026-12-01":
        raise RuntimeError("Invalid production cutoff")


    stopped = False

    def stop(signum, frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    started = monotonic()

    with import_lock(database):
        with closing(connect_database(
            database, readonly=False
        )) as db:
            count = ingest_recent(
                db, args.log_root,
                args.first_date,
                should_stop=lambda: stopped,
            )

            if production_recent and not stopped:
                baseline = historical_baseline(historical)

                reconstructed = reconstruct_with_recovery(
                    db, baseline,
                    should_stop=lambda: stopped,
                )

                print(
                    f"Reconstructed {reconstructed} water records",
                    flush=True
                )

            if production_recent and not stopped:
                summaries = update_water(db)
                print(
                    f"Updated water summaries: {summaries}",
                    flush=True,
                )

            if production_recent and not stopped:
                summaries = update_environment(db)
                print(
                    f"Updated environment summaries: {summaries}",
                    flush=True,
                )

            if production_recent and not stopped:
                from monitor.db.recent_pump_coverage import (
                    update_with_recovery,
                )
                covered = update_with_recovery(
                    db, baseline,
                    should_stop=lambda: stopped,
                )
                print(
                    f"Updated coverage for {covered} water records",
                    flush=True,
                )

    print(
        f"Ingested {count} records in "
        f"{monotonic() - started:.3f}s",
        flush=True
    )

    return 130 if stopped else 0


if __name__ == "__main__":
    raise SystemExit(main())
