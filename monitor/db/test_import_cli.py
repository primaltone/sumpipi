"""CLI regression and process recovery tests."""

from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, sleep
import hashlib
import os
import signal
import subprocess
import sys
import unittest

from monitor.db.initialize import (
    initialize_database,
    connect_database,
)

from monitor.db.import_cli import (
    build_parser,
    format_duration,
    import_lock,
    ImportLockError,
    StopRequest,
    stop_signals,
)

from monitor.db.test_batches import WATER1, BAD


class ImportCLITests(unittest.TestCase):

    def setUp(self):

        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.root = Path(self.temp.name)
        self.database = self.root / "test.db"
        self.logs = self.root / "logs"

        initialize_database(self.database)

        self.source = (
            self.logs
            / "2020-01-01/sump_distance.txt"
        )

        self.source.parent.mkdir(parents=True)

        self.source.write_bytes(
            (WATER1 * 99 + BAD) * 100
        )

        self.expected_lines = 10000
        self.expected_valid = 9900
        self.expected_invalid = 100

    def command(self, *args):

        return [
            sys.executable,
            "-m",
            "monitor.db.import_cli",
            "--database",
            str(self.database),
            "--log-root",
            str(self.logs),
            "--batch-size",
            "500",
            *args,
        ]

    def run_cli(self, *args):

        return subprocess.run(
            self.command(*args),
            capture_output=True,
            text=True,
            timeout=30
        )

    def counts(self):

        with closing(
            connect_database(self.database)
        ) as db:

            return tuple(
                db.execute(
                    f"SELECT COUNT(*) FROM {table}"
                ).fetchone()[0]

                for table in (
                    "source_files",
                    "water_samples",
                    "import_errors",
                )
            )

    def checkpoint(self):

        with closing(
            connect_database(self.database)
        ) as db:

            row = db.execute("""
                SELECT imported_lines,
                       imported_bytes,
                       import_status
                FROM source_files
            """).fetchone()

            return tuple(row) if row else None

    def verify_complete(self):

        self.assertEqual(
            self.counts(),
            (
                1,
                self.expected_valid,
                self.expected_invalid
            )
        )

        with closing(
            connect_database(self.database)
        ) as db:

            row = db.execute("""
                SELECT *
                FROM source_files
            """).fetchone()

            self.assertEqual(
                row["import_status"], "complete"
            )

            self.assertEqual(
                row["imported_lines"],
                self.expected_lines
            )

            self.assertEqual(
                row["imported_bytes"],
                self.source.stat().st_size
            )

            self.assertEqual(
                row["sha256"],
                hashlib.sha256(
                    self.source.read_bytes()
                ).hexdigest()
            )

            self.assertEqual(
                db.execute(
                    "PRAGMA integrity_check"
                ).fetchone()[0],
                "ok"
            )

            self.assertEqual(
                db.execute(
                    "PRAGMA foreign_key_check"
                ).fetchall(),
                []
            )

            offsets = db.execute("""
                SELECT source_offset
                FROM water_samples
                UNION ALL
                SELECT source_offset
                FROM import_errors
                ORDER BY source_offset
            """)

            with self.source.open("rb") as stream:

                for row in offsets:

                    self.assertEqual(
                        row[0], stream.tell()
                    )

                    self.assertTrue(
                        stream.readline()
                    )

                self.assertEqual(
                    stream.read(), b""
                )

    def test_default_arguments(self):

        args = build_parser().parse_args([])

        self.assertEqual(args.batch_size, 5000)
        self.assertEqual(args.sensor, "both")
        self.assertFalse(args.dry_run)

    def test_duration_format(self):

        self.assertEqual(
            format_duration(3661),
            "01:01:01"
        )

        self.assertEqual(
            format_duration(0),
            "00:00:00"
        )

        self.assertEqual(
            format_duration(None),
            "unknown"
        )

    def test_invalid_batch_size(self):

        result = self.run_cli(
            "--batch-size", "0"
        )

        self.assertEqual(result.returncode, 2)
        self.assertEqual(self.counts(), (0, 0, 0))

    def test_invalid_sensor(self):

        result = self.run_cli(
            "--sensor", "invalid"
        )

        self.assertEqual(result.returncode, 2)

    def test_invalid_date_range(self):

        result = self.run_cli(
            "--first-date", "2020-02-01",
            "--last-date", "2020-01-01"
        )

        self.assertEqual(result.returncode, 1)
        self.assertEqual(self.counts(), (0, 0, 0))

    def test_dry_run_no_writes(self):

        result = self.run_cli("--dry-run")

        self.assertEqual(result.returncode, 0)
        self.assertIn("DRY RUN", result.stdout)
        self.assertEqual(self.counts(), (0, 0, 0))

    def test_date_filter(self):

        result = self.run_cli(
            "--first-date", "2021-01-01"
        )

        self.assertEqual(result.returncode, 0)
        self.assertEqual(self.counts(), (0, 0, 0))

    def test_sensor_filter(self):

        result = self.run_cli(
            "--sensor", "environment"
        )

        self.assertEqual(result.returncode, 0)
        self.assertEqual(self.counts(), (0, 0, 0))

    def test_lock_exclusion(self):

        with import_lock(self.database):

            with self.assertRaises(ImportLockError):

                with import_lock(self.database):
                    pass

    def test_lock_reacquisition(self):

        with import_lock(self.database):
            pass

        with import_lock(self.database):
            pass

    def test_second_process_rejected(self):

        with import_lock(self.database):

            result = self.run_cli()

            self.assertEqual(result.returncode, 1)

            self.assertIn(
                "Importer already running",
                result.stderr
            )

        self.assertEqual(self.counts(), (0, 0, 0))

    def test_signal_handler_restored(self):

        stop = StopRequest()

        previous = signal.getsignal(signal.SIGINT)

        with stop_signals(stop):

            signal.raise_signal(signal.SIGINT)

            self.assertTrue(stop())

        self.assertEqual(
            signal.getsignal(signal.SIGINT),
            previous
        )

    def test_complete_import(self):

        result = self.run_cli()

        self.assertEqual(
            result.returncode, 0, result.stderr
        )

        self.assertIn(
            "ETA 00:00:00", result.stdout
        )

        self.verify_complete()

    def test_repeat_import(self):

        first = self.run_cli()

        self.assertEqual(first.returncode, 0)

        second = self.run_cli()

        self.assertEqual(second.returncode, 0)

        self.assertIn(
            "Previously complete files skipped: 1",
            second.stdout
        )

        self.verify_complete()

    def test_verify_completed_import(self):

        self.assertEqual(
            self.run_cli().returncode, 0
        )

        result = self.run_cli(
            "--verify-complete"
        )

        self.assertEqual(result.returncode, 0)

        self.assertIn(
            "New records: 0", result.stdout
        )

        self.verify_complete()

    def test_changed_completed_source(self):

        self.assertEqual(
            self.run_cli().returncode, 0
        )

        metadata = self.source.stat()

        data = self.source.read_bytes()

        self.source.write_bytes(
            data.replace(b"10.48", b"10.49")
        )

        os.utime(
            self.source,
            ns=(
                metadata.st_atime_ns,
                metadata.st_mtime_ns
            )
        )

        result = self.run_cli(
            "--verify-complete"
        )

        self.assertEqual(result.returncode, 1)

        self.assertEqual(
            self.checkpoint()[2],
            "changed"
        )

        self.assertEqual(
            self.counts(), (1, 9900, 100)
        )

    def interrupted_import(self, signum):

        # Use the actual importer CLI with a small
        # delay after each committed batch so the
        # parent can interrupt it deterministically.

        worker = """
import sys
from time import sleep
from monitor.db import import_cli

original = import_cli.import_source

def delayed_import(*args, **kwargs):
    callback = kwargs.get("on_batch")

    def delayed_callback(result, checkpoint):
        if callback is not None:
            callback(result, checkpoint)
        sleep(0.15)

    kwargs["on_batch"] = delayed_callback
    return original(*args, **kwargs)

import_cli.import_source = delayed_import
raise SystemExit(import_cli.main(sys.argv[1:]))
"""

        command = [
            sys.executable,
            "-c",
            worker,
            *self.command()[3:]
        ]

        with subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True
        ) as process:

            try:

                deadline = monotonic() + 15

                while monotonic() < deadline:

                    checkpoint = self.checkpoint()

                    if (
                        checkpoint
                        and checkpoint[0] >= 500
                        and checkpoint[2] == "partial"
                    ):
                        break

                    if process.poll() is not None:
                        self.fail(
                            "Importer exited prematurely"
                        )

                    sleep(0.025)

                else:
                    self.fail(
                        "Timed out awaiting checkpoint"
                    )

                process.send_signal(signum)

                stdout, stderr = process.communicate(
                    timeout=15
                )

                expected = (
                    130
                    if signum == signal.SIGTERM
                    else -signal.SIGKILL
                )

                self.assertEqual(
                    process.returncode,
                    expected,
                    stdout + stderr
                )

            finally:

                if process.poll() is None:
                    process.kill()
                    process.communicate()

        checkpoint = self.checkpoint()

        self.assertEqual(
            checkpoint[2], "partial"
        )

        self.assertGreater(
            checkpoint[0], 0
        )

        self.assertLess(
            checkpoint[0],
            self.expected_lines
        )

        with closing(
            connect_database(self.database)
        ) as db:

            self.assertEqual(
                db.execute(
                    "PRAGMA integrity_check"
                ).fetchone()[0],
                "ok"
            )

        counts = self.counts()

        self.assertEqual(
            counts[1] + counts[2],
            checkpoint[0]
        )

        print(
            f"\nInterrupted by {signal.Signals(signum).name}: "
            f"{checkpoint[0]} committed records",
            flush=True
        )

        result = self.run_cli()

        self.assertEqual(
            result.returncode, 0, result.stderr
        )

        self.verify_complete()

    def test_sigterm_resume(self):

        self.interrupted_import(
            signal.SIGTERM
        )

    def test_sigkill_resume(self):

        self.interrupted_import(
            signal.SIGKILL
        )


if __name__ == "__main__":
    unittest.main()
