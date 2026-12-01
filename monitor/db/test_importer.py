from datetime import date
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import hashlib
import os
import unittest

from monitor.db.discovery import discover_files

from monitor.db.initialize import (
    initialize_database,
    connect_database,
)

from monitor.db.batches import (
    get_checkpoint,
    CheckpointError,
)

from monitor.db.sources import SourceChangedError

from monitor.db.importer import (
    import_source,
    read_snapshot,
)

from monitor.db.test_batches import (
    WATER1, WATER2, ENVIRONMENT, BAD
)


class ImporterTests(unittest.TestCase):

    def setUp(self):

        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.root = Path(self.temp.name)
        self.logs = self.root / "logs"
        self.database = self.root / "test.db"

        initialize_database(self.database)

        self.db = connect_database(
            self.database, readonly=False
        )

        self.addCleanup(
            lambda: self.db.close()
        )

    def create(self, records, sensor="water"):

        filename = (
            "sump_distance.txt"
            if sensor == "water"
            else "temp_humidity.txt"
        )

        self.path = (
            self.logs / "2020-01-01" / filename
        )

        self.path.parent.mkdir(
            parents=True, exist_ok=True
        )

        self.path.write_bytes(b"".join(records))

        return self.source()

    def source(self):

        return discover_files(
            self.logs,
            today=date(2026, 12, 1)
        )[0]

    def count(self, table):

        return self.db.execute(
            f"SELECT COUNT(*) FROM {table}"
        ).fetchone()[0]

    def test_snapshot(self):

        source = self.create([WATER1, WATER2])

        data, digest = read_snapshot(source)

        self.assertEqual(data, WATER1 + WATER2)

        self.assertEqual(
            digest,
            hashlib.sha256(data).hexdigest()
        )

    def test_water_import(self):

        source = self.create([WATER1, WATER2])

        result = import_source(self.db, source)

        self.assertEqual(result.status, "complete")
        self.assertEqual(result.records, 2)
        self.assertEqual(result.valid_records, 2)
        self.assertEqual(result.batches, 1)
        self.assertEqual(self.count("water_samples"), 2)

    def test_environment_import(self):

        source = self.create(
            [ENVIRONMENT, ENVIRONMENT],
            sensor="environment"
        )

        result = import_source(self.db, source)

        self.assertEqual(result.valid_records, 2)

        self.assertEqual(
            self.count("environment_samples"), 2
        )

    def test_mixed_records(self):

        source = self.create([WATER1, BAD, WATER2])

        result = import_source(self.db, source)

        self.assertEqual(result.valid_records, 2)
        self.assertEqual(result.invalid_records, 1)
        self.assertEqual(self.count("import_errors"), 1)

    def test_multiple_batches(self):

        source = self.create([WATER1] * 7)

        result = import_source(
            self.db, source, batch_size=3
        )

        self.assertEqual(result.batches, 3)
        self.assertEqual(result.records, 7)

    def test_partial_import(self):

        source = self.create([WATER1] * 7)

        result = import_source(
            self.db, source,
            batch_size=3, max_batches=1
        )

        self.assertEqual(result.status, "partial")
        self.assertEqual(result.records, 3)

        checkpoint = get_checkpoint(
            self.db, result.source_id
        )

        self.assertEqual(
            checkpoint.imported_bytes,
            3 * len(WATER1)
        )

    def test_resume_after_reopen(self):

        source = self.create([WATER1] * 7)

        import_source(
            self.db, source,
            batch_size=3, max_batches=1
        )

        self.db.close()

        self.db = connect_database(
            self.database, readonly=False
        )

        result = import_source(
            self.db, source, batch_size=2
        )

        self.assertEqual(result.records, 4)
        self.assertEqual(result.status, "complete")
        self.assertEqual(self.count("water_samples"), 7)

    def test_completed_import_is_idempotent(self):

        source = self.create([WATER1])

        import_source(self.db, source)

        result = import_source(self.db, source)

        self.assertEqual(result.records, 0)
        self.assertEqual(result.batches, 0)
        self.assertEqual(self.count("water_samples"), 1)

    def test_empty_source(self):

        source = self.create([])

        result = import_source(self.db, source)

        self.assertEqual(result.status, "complete")
        self.assertEqual(result.records, 0)

    def test_stop_before_first_batch(self):

        source = self.create([WATER1])

        result = import_source(
            self.db, source,
            should_stop=lambda: True
        )

        self.assertEqual(result.status, "pending")
        self.assertEqual(result.records, 0)

    def test_stop_between_batches(self):

        source = self.create([WATER1] * 5)

        stopped = False

        def on_batch(result, checkpoint):
            nonlocal stopped
            stopped = True

        result = import_source(
            self.db, source,
            batch_size=2,
            should_stop=lambda: stopped,
            on_batch=on_batch
        )

        self.assertEqual(result.status, "partial")
        self.assertEqual(result.records, 2)

    def test_callback_interruption(self):

        source = self.create([WATER1] * 5)

        def interrupt(result, checkpoint):
            raise KeyboardInterrupt()

        with self.assertRaises(KeyboardInterrupt):

            import_source(
                self.db, source,
                batch_size=2,
                on_batch=interrupt
            )

        self.assertEqual(self.count("water_samples"), 2)

        result = import_source(self.db, source)

        self.assertEqual(result.records, 3)
        self.assertEqual(self.count("water_samples"), 5)

    def test_growth_after_partial_import(self):

        source = self.create([WATER1, WATER2])

        import_source(
            self.db, source,
            batch_size=1, max_batches=1
        )

        with self.path.open("ab") as stream:
            stream.write(WATER1)

        with self.assertRaises(SourceChangedError):
            import_source(self.db, self.source())

        self.assertEqual(self.count("water_samples"), 1)

        status = self.db.execute("""
            SELECT import_status FROM source_files
        """).fetchone()[0]

        self.assertEqual(status, "changed")

    def test_same_size_content_change(self):

        source = self.create([WATER1, WATER2])

        import_source(
            self.db, source,
            batch_size=1, max_batches=1
        )

        data = self.path.read_bytes()

        self.path.write_bytes(
            data.replace(b"10.48", b"10.49")
        )

        os.utime(
            self.path,
            ns=(source.mtime_ns, source.mtime_ns)
        )

        with self.assertRaises(SourceChangedError):
            import_source(self.db, self.source())

        self.assertEqual(self.count("water_samples"), 1)

    def test_missing_source(self):

        source = self.create([WATER1])

        self.path.unlink()

        with self.assertRaises(FileNotFoundError):
            import_source(self.db, source)

        status = self.db.execute("""
            SELECT import_status FROM source_files
        """).fetchone()[0]

        self.assertEqual(status, "changed")

    def test_source_size_limit(self):

        source = self.create([WATER1])

        with patch(
            "monitor.db.importer.MAX_SOURCE_BYTES",
            10
        ):
            with self.assertRaises(ValueError):
                import_source(self.db, source)

        self.assertEqual(self.count("water_samples"), 0)

    def test_invalid_batch_size(self):

        source = self.create([WATER1])

        for value in (0, -1, True, 50001):

            with self.assertRaises(ValueError):

                import_source(
                    self.db, source,
                    batch_size=value
                )

    def test_invalid_batch_limit(self):

        source = self.create([WATER1])

        with self.assertRaises(ValueError):

            import_source(
                self.db, source,
                max_batches=-1
            )

    def test_checkpoint_line_boundary(self):

        source = self.create([WATER1, WATER2])

        result = import_source(
            self.db, source,
            batch_size=1, max_batches=1
        )

        with self.db:

            self.db.execute("""
                UPDATE source_files
                SET imported_bytes = imported_bytes - 1
                WHERE id = ?
            """, (result.source_id,))

        with self.assertRaises(CheckpointError):
            import_source(self.db, source)

    def test_final_record_without_newline(self):

        source = self.create(
            [WATER1, WATER2.rstrip(b"\n")]
        )

        result = import_source(
            self.db, source, batch_size=1
        )

        self.assertEqual(result.status, "complete")
        self.assertEqual(result.valid_records, 2)

    def test_exact_offsets_after_resume(self):

        source = self.create([WATER1, BAD, WATER2])

        import_source(
            self.db, source,
            batch_size=1, max_batches=2
        )

        import_source(self.db, source)

        rows = self.db.execute("""
            SELECT source_offset, source_line
            FROM water_samples
            ORDER BY source_offset
        """).fetchall()

        self.assertEqual(
            [tuple(row) for row in rows],
            [
                (0, 1),
                (len(WATER1) + len(BAD), 3)
            ]
        )

    def test_active_transaction_rejected(self):

        source = self.create([WATER1])

        self.db.execute("BEGIN")

        try:

            with self.assertRaises(CheckpointError):
                import_source(self.db, source)

        finally:
            self.db.rollback()


if __name__ == "__main__":
    unittest.main()
