"""Regression tests for append-aware ingestion."""

import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from monitor.db.initialize import (
    initialize_database,
    connect_database,
)
from monitor.db.incremental import import_incremental
from monitor.db.sources import SourceChangedError
from monitor.db.test_batches import (
    WATER1, WATER2, ENVIRONMENT, BAD
)


class IncrementalTests(unittest.TestCase):

    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.root = Path(self.temp.name)
        self.database = self.root / "recent.db"

        initialize_database(self.database)

        self.db = connect_database(
            self.database, readonly=False
        )
        self.addCleanup(lambda: self.db.close())

        self.relative = "2020-01-01/sump_distance.txt"
        self.path = self.root / self.relative
        self.path.parent.mkdir()

    def ingest(self, **kwargs):
        return import_incremental(
            self.db, self.root,
            self.relative, "water", **kwargs
        )

    def append(self, data):
        with self.path.open("ab") as stream:
            stream.write(data)

    def count(self, table="water_samples"):
        return self.db.execute(
            f"SELECT COUNT(*) FROM {table}"
        ).fetchone()[0]

    def test_initial_import(self):
        self.path.write_bytes(WATER1 + WATER2)
        self.assertEqual(self.ingest(), 2)
        self.assertEqual(self.count(), 2)

    def test_sync_precedes_checkpoint_advance(self):
        self.path.write_bytes(WATER1)
        sync = os.fsync
        calls = []

        def verify(fd):
            calls.append(os.fstat(fd).st_ino)
            self.assertEqual(self.count("source_files"), 0)
            sync(fd)

        with patch("monitor.db.incremental.os.fsync", side_effect=verify):
            self.assertEqual(self.ingest(), 1)
        self.assertEqual(calls, [
            self.path.stat().st_ino, self.path.parent.stat().st_ino, self.root.stat().st_ino,
        ])

    def test_sync_failure_preserves_last_checkpoint(self):
        self.path.write_bytes(WATER1)
        self.assertEqual(self.ingest(), 1)
        self.append(WATER2)
        with patch("monitor.db.incremental.os.fsync", side_effect=OSError("simulated sync failure")):
            with self.assertRaises(OSError):
                self.ingest()
        self.assertEqual(self.count(), 1)
        status = self.db.execute("SELECT import_status, imported_lines FROM source_files").fetchone()
        self.assertEqual(tuple(status), ("complete", 1))
        self.assertEqual(self.ingest(), 1)
        self.assertEqual(self.count(), 2)

    def test_repeat_no_duplicates(self):
        self.path.write_bytes(WATER1)
        self.ingest()
        self.assertEqual(self.ingest(), 0)
        self.assertEqual(self.count(), 1)

    def test_append(self):
        self.path.write_bytes(WATER1)
        self.ingest()
        self.append(WATER2)
        self.assertEqual(self.ingest(), 1)
        self.assertEqual(self.count(), 2)

    def test_partial_line(self):
        self.path.write_bytes(WATER1 + WATER2[:20])
        self.assertEqual(self.ingest(), 1)
        self.append(WATER2[20:])
        self.assertEqual(self.ingest(), 1)
        self.assertEqual(self.count(), 2)

    def test_empty_file(self):
        self.path.write_bytes(b"")
        self.assertEqual(self.ingest(), 0)
        self.append(WATER1)
        self.assertEqual(self.ingest(), 1)

    def test_truncation(self):
        self.path.write_bytes(WATER1 + WATER2)
        self.ingest()
        self.path.write_bytes(WATER1)

        with self.assertRaises(SourceChangedError):
            self.ingest()

        self.assertEqual(self.count(), 2)

    def test_replacement(self):
        self.path.write_bytes(WATER1)
        self.ingest()

        replacement = self.path.with_suffix(".new")
        replacement.write_bytes(WATER1)
        replacement.replace(self.path)

        with self.assertRaises(SourceChangedError):
            self.ingest()

        self.assertEqual(self.count(), 1)

    def test_prefix_modification(self):
        self.path.write_bytes(WATER1)
        self.ingest()
        self.path.write_bytes(
            WATER1.replace(b"10.48", b"10.49")
            + WATER2
        )

        with self.assertRaises(SourceChangedError):
            self.ingest()

        self.assertEqual(self.count(), 1)

    def test_restart(self):
        self.path.write_bytes(WATER1)
        self.ingest()
        self.db.close()

        self.db = connect_database(
            self.database, readonly=False
        )

        self.append(WATER2)
        self.assertEqual(self.ingest(), 1)
        self.assertEqual(self.count(), 2)

    def test_interruption(self):
        self.path.write_bytes(WATER1 * 5)

        calls = 0

        def stop():
            nonlocal calls
            calls += 1
            return calls > 1

        self.assertEqual(
            self.ingest(
                batch_size=2, should_stop=stop
            ), 2
        )

        self.assertEqual(self.ingest(), 3)
        self.assertEqual(self.count(), 5)

    def test_invalid_record(self):
        self.path.write_bytes(WATER1 + BAD)
        self.assertEqual(self.ingest(), 2)
        self.assertEqual(self.count(), 1)
        self.assertEqual(self.count("import_errors"), 1)

    def test_environment(self):
        relative = "2020-01-01/temp_humidity.txt"
        path = self.root / relative
        path.write_bytes(ENVIRONMENT)

        self.assertEqual(
            import_incremental(
                self.db, self.root,
                relative, "environment"
            ), 1
        )

        self.assertEqual(
            self.count("environment_samples"), 1
        )


if __name__ == "__main__":
    unittest.main()
