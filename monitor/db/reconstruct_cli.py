"""Execute historical pump activity reconstruction."""

import argparse
import json
import math
import signal

from contextlib import closing
from dataclasses import asdict
from datetime import datetime, timedelta
from pathlib import Path
from time import monotonic

from monitor.db.initialize import connect_database
from monitor.db.import_cli import import_lock, ImportLockError
from monitor.db import reconstruct_preflight
from monitor.db.activity_writer import reconstruct_database
from monitor.db.resolutions import (
    DEFAULT_CONFIG,
    load_resolutions,
)
from monitor.notifications.ntfy import (
    notify,
    NotificationError,
)


def duration(seconds):
    if seconds is None:
        return "unknown"

    hours, remainder = divmod(int(seconds), 3600)
    minutes, seconds = divmod(remainder, 60)

    return f"{hours:02d}:{minutes:02d}:{seconds:02d}"


class ProgressReporter:

    def __init__(self, notify_hours=0):
        self.notify_interval = notify_hours * 3600
        self.last_notification = monotonic()

    def __call__(self, event):
        percent = event["percent"]

        percent_text = (
            f"{percent:.3f}%"
            if percent is not None else "unknown"
        )

        fields = [
            f"Progress: {percent_text}",
            f"Phase: {event['phase']}",
            (
                f"Observations: "
                f"{event['observations']:,}/"
                f"{event['expected_observations']:,}"
            ),
            (
                f"Rate: "
                f"{event['observations_per_second']:,.0f}/s"
            ),
            (
                f"Accepted cycles: "
                f"{event['accepted_cycles']:,}"
            ),
            (
                f"Accepted hours: "
                f"{event['accepted_runtime_ms']/3600000:.2f}"
            ),
            (
                f"Provisional cycles: "
                f"{event['provisional_cycles']:,}"
            ),
            (
                f"Discontinuities: "
                f"{event['discontinuities']:,}"
            ),
            (
                f"Elapsed: "
                f"{duration(event['elapsed_seconds'])}"
            ),
            f"ETA {duration(event['eta_seconds'])}",
        ]

        print(" | ".join(fields), flush=True)

        now = monotonic()

        if (
            self.notify_interval <= 0
            or event["phase"] != "scanning"
            or now - self.last_notification
                < self.notify_interval
        ):
            return

        self.last_notification = now

        if event["eta_seconds"] is not None:
            completion = (
                datetime.now().astimezone()
                + timedelta(seconds=event["eta_seconds"])
            )

            fields.append(
                "Estimated completion: "
                + completion.strftime("%b %d, %I:%M %p")
            )

        fields.append("Activity totals are not yet committed.")

        try:
            notify(
                "\n".join(fields),
                title="SumpPi Reconstruction Progress",
                channel="development",
                priority="default",
                timeout=5,
                attempts=2,
                retry_delay=1,
            )

        except NotificationError as exc:
            print(
                f"Progress notification failed: {exc}",
                flush=True,
            )


def cancel(signum, frame):
    raise KeyboardInterrupt(
        f"Interrupted by {signal.Signals(signum).name}"
    )


class ReconstructionArgumentParser(argparse.ArgumentParser):

    def error(self, message):
        self.print_usage()
        self.exit(64, f"Argument error: {message}" + chr(10))


def main():
    parser = ReconstructionArgumentParser(
        description="Reconstruct historical pump activity"
    )

    parser.add_argument(
        "--database", required=True, type=Path
    )

    parser.add_argument(
        "--log-root",
        type=Path,
        default=Path.home() / "logs",
    )

    parser.add_argument(
        "--resolutions",
        type=Path,
        default=DEFAULT_CONFIG,
    )

    parser.add_argument(
        "--progress-seconds",
        type=float,
        default=60,
    )

    parser.add_argument(
        "--notify-hours",
        type=float,
        default=0,
    )

    args = parser.parse_args()

    if (
        not math.isfinite(args.progress_seconds)
        or args.progress_seconds <= 0
    ):
        parser.error("Invalid progress interval")

    if (
        not math.isfinite(args.notify_hours)
        or args.notify_hours < 0
    ):
        parser.error("Invalid notification interval")

    signal.signal(signal.SIGTERM, cancel)
    signal.signal(signal.SIGINT, cancel)

    try:
        database = args.database.resolve(strict=True)
        resolutions = load_resolutions(args.resolutions)

        print("Database:", args.database.resolve())
        print("Log root:", args.log_root.resolve())
        print("Configured resolutions:", len(resolutions))
        print("Reconstruction starting.", flush=True)

        with import_lock(database):

            print("Exclusive database lock acquired.", flush=True)

            if database == reconstruct_preflight.DATABASE.resolve():
                reconstruct_preflight.main()

            with closing(
                connect_database(
                    database,
                    readonly=False,
                )
            ) as db:

                result = reconstruct_database(
                    db,
                    resolutions=resolutions,
                    log_root=args.log_root,
                    progress=ProgressReporter(
                        args.notify_hours
                    ),
                    progress_seconds=args.progress_seconds,
                )

        print("Committed reconstruction result:")
        print(json.dumps(asdict(result), indent=2))

        if result.status == "partial":
            print(
                "WARNING: Reconstruction committed "
                "with partial analytical coverage.",
                flush=True,
            )
            return 2

        if result.status != "complete":
            raise RuntimeError(
                f"Unexpected result status: {result.status}"
            )

        print("Reconstruction complete.", flush=True)

        return 0

    except ImportLockError:
        print(
            "Reconstruction refused: database writer lock is held.",
            flush=True,
        )
        return 75

    except KeyboardInterrupt as exc:
        print(f"Reconstruction interrupted: {exc}", flush=True)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
