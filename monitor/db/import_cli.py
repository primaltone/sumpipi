"""Command-line interface for historical SumpPi imports."""

import argparse
from contextlib import contextmanager, closing
import fcntl
import math
import os
from pathlib import Path
import signal
import sys
from time import monotonic

from monitor.db.discovery import (
    discover_files,
    DEFAULT_LOG_ROOT,
)

from monitor.db.initialize import (
    connect_database,
    DEVELOPMENT_DATABASE,
)

from monitor.db.importer import import_source
from monitor.db.batches import DEFAULT_BATCH_SIZE


class ImportLockError(RuntimeError):
    """Another importer holds the database lock."""


@contextmanager
def import_lock(database):

    path = Path(str(database) + ".import.lock")

    fd = os.open(
        path,
        os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
        0o640
    )

    try:

        try:
            fcntl.flock(
                fd,
                fcntl.LOCK_EX | fcntl.LOCK_NB
            )

        except BlockingIOError as exc:

            raise ImportLockError(
                f"Importer already running: {database}"
            ) from exc

        yield

    finally:
        os.close(fd)


class StopRequest:

    def __init__(self):
        self.requested = False

    def handler(self, signum, frame):
        self.requested = True

    def __call__(self):
        return self.requested


@contextmanager
def stop_signals(stop):

    previous = {}

    try:

        for signum in (
            signal.SIGINT,
            signal.SIGTERM
        ):
            previous[signum] = signal.signal(
                signum, stop.handler
            )

        yield

    finally:

        for signum, handler in previous.items():
            signal.signal(signum, handler)


def positive_integer(value):

    number = int(value)

    if number <= 0:
        raise argparse.ArgumentTypeError(
            "Value must be positive"
        )

    return number


def positive_seconds(value):

    number = float(value)

    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError(
            "Value must be finite and positive"
        )

    return number


def batch_size_value(value):

    number = positive_integer(value)

    if number > 50000:
        raise argparse.ArgumentTypeError(
            "Maximum batch size is 50000"
        )

    return number


def format_duration(seconds):

    if seconds is None:
        return "unknown"

    seconds = max(0, int(seconds))

    hours, remainder = divmod(seconds, 3600)
    minutes, seconds = divmod(remainder, 60)

    return f"{hours:02d}:{minutes:02d}:{seconds:02d}"


def build_parser():

    parser = argparse.ArgumentParser(
        description="Import closed SumpPi historical logs"
    )

    parser.add_argument(
        "--database",
        type=Path,
        default=DEVELOPMENT_DATABASE
    )

    parser.add_argument(
        "--log-root",
        type=Path,
        default=DEFAULT_LOG_ROOT
    )

    parser.add_argument("--first-date")
    parser.add_argument("--last-date")

    parser.add_argument(
        "--sensor",
        choices=("water", "environment", "both"),
        default="both"
    )

    parser.add_argument(
        "--batch-size",
        type=batch_size_value,
        default=DEFAULT_BATCH_SIZE
    )

    parser.add_argument(
        "--max-files",
        type=positive_integer
    )

    parser.add_argument(
        "--progress-seconds",
        type=positive_seconds,
        default=10
    )

    parser.add_argument(
        "--dry-run",
        action="store_true"
    )

    parser.add_argument(
        "--verify-complete",
        action="store_true"
    )

    return parser


def select_sources(args):

    sources = discover_files(
        args.log_root,
        first_date=args.first_date,
        last_date=args.last_date,
        sensor_type=(
            None if args.sensor == "both"
            else args.sensor
        )
    )

    if args.max_files is not None:
        sources = sources[:args.max_files]

    return sources


def run_import(db, sources, args, stop):

    started = monotonic()
    last_report = started

    existing = {
        row["relative_path"]: row
        for row in db.execute("""
            SELECT relative_path,
                   imported_bytes,
                   import_status,
                   size_bytes,
                   mtime_ns,
                   sensor_type,
                   log_date
            FROM source_files
        """)
    }

    total_bytes = sum(
        source.size_bytes
        for source in sources
    )

    baseline = 0

    for source in sources:

        row = existing.get(source.relative_path)

        if row is None:
            continue

        if (
            row["import_status"] in ("changed", "error")
            or row["size_bytes"] != source.size_bytes
            or row["mtime_ns"] != source.mtime_ns
            or row["sensor_type"] != source.sensor_type
            or row["log_date"] != source.log_date
        ):
            raise RuntimeError(
                "Source requires review: "
                + source.relative_path
            )

        baseline += row["imported_bytes"]

    new_bytes = 0
    new_records = 0
    valid_records = 0
    invalid_records = 0
    completed = 0
    skipped = 0

    def report():

        elapsed = monotonic() - started

        processed = baseline + new_bytes

        percent = (
            100 * processed / total_bytes
            if total_bytes else 100
        )

        rate = (
            new_bytes / elapsed
            if elapsed > 0 else 0
        )

        remaining = max(
            0, total_bytes - processed
        )

        eta = (
            0 if remaining == 0
            else remaining / rate if rate > 0
            else None
        )

        print(
            f"Progress: {percent:.3f}% | "
            f"{processed:,}/{total_bytes:,} bytes | "
            f"{new_records:,} new records | "
            f"{rate / 1024**2:.3f} MiB/s | "
            f"ETA {format_duration(eta)}",
            flush=True
        )

    def on_batch(result, checkpoint):

        nonlocal new_bytes
        nonlocal new_records
        nonlocal valid_records
        nonlocal invalid_records
        nonlocal last_report

        new_bytes += result.bytes_processed
        new_records += result.records
        valid_records += result.valid_records
        invalid_records += result.invalid_records

        now = monotonic()

        if now - last_report >= args.progress_seconds:
            report()
            last_report = now

    print("Selected files:", len(sources))
    print("Selected bytes:", total_bytes)
    print("Previously imported bytes:", baseline)

    report()

    for source in sources:

        if stop():
            break

        row = existing.get(source.relative_path)

        if (
            row is not None
            and row["import_status"] == "complete"
            and not args.verify_complete
        ):

            skipped += 1
            continue

        result = import_source(
            db,
            source,
            batch_size=args.batch_size,
            should_stop=stop,
            on_batch=on_batch
        )

        if result.status == "complete":
            completed += 1

        print(
            f"{source.relative_path}: "
            f"{result.status}, "
            f"{result.records:,} new records, "
            f"{result.invalid_records:,} rejected",
            flush=True
        )

    print()
    report()

    print("Completed or verified files:", completed)
    print("Previously complete files skipped:", skipped)
    print("New records:", new_records)
    print("New valid records:", valid_records)
    print("New invalid records:", invalid_records)
    print("New bytes:", new_bytes)

    print(
        "Elapsed:",
        format_duration(monotonic() - started)
    )

    if stop():
        print(
            "Interrupted. Committed checkpoints retained."
        )
        return 130

    print("Import finished.")
    return 0


def main(argv=None):

    args = build_parser().parse_args(argv)

    try:

        sources = select_sources(args)

        if args.dry_run:

            print("DRY RUN — no database writes")
            print("Selected files:", len(sources))

            print(
                "Selected bytes:",
                sum(s.size_bytes for s in sources)
            )

            for source in sources[:10]:
                print(
                    source.relative_path,
                    source.size_bytes
                )

            if len(sources) > 10:
                print(
                    f"... {len(sources) - 10} more files"
                )

            return 0

        database = args.database.resolve(strict=True)

        stop = StopRequest()

        with import_lock(database):

            with stop_signals(stop):

                with closing(
                    connect_database(
                        database,
                        readonly=False
                    )
                ) as db:

                    return run_import(
                        db, sources, args, stop
                    )

    except (OSError, RuntimeError, ValueError) as exc:

        print(
            f"Import error: {exc}",
            file=sys.stderr
        )

        return 1


if __name__ == "__main__":
    raise SystemExit(main())
