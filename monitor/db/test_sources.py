from contextlib import closing
from dataclasses import replace
from datetime import date
from pathlib import Path
from tempfile import TemporaryDirectory
import hashlib
import os
import unittest

from monitor.db.discovery import discover_files

from monitor.db.initialize import (
    initialize_database,
    connect_database,
)

from monitor.db.sources import (
    fingerprint_source,
    register_source,
    verify_fingerprint,
    SourceChangedError,
)


class SourceTests(unittest.TestCase):

    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.root = Path(self.temp.name)

        self.logs = self.root / "logs"
        self.path = (
            self.logs
            / "2020-01-01/sump_distance.txt"
        )

        self.path.parent.mkdir(parents=True)
        self.path.write_bytes(b"sample\n")

        self.database = self.root / "test.db"

        initialize_database(self.database)

        self.db = connect_database(
            self.database,
            readonly=False
        )

        self.addCleanup(self.db.close)

    def source(self):
        return discover_files(
            self.logs,
            today=date(2026, 12, 1)
        )[0]

    def register(self):
        return register_source(
            self.db,
            self.source()
        )

    def row(self):
        return self.db.execute("""
            SELECT * FROM source_files
        """).fetchone()

    def test_register_new_source(self):
        result = self.register()

        self.assertTrue(result.created)
        self.assertEqual(result.status, "pending")
        self.assertEqual(self.row()["imported_bytes"], 0)
        self.assertEqual(self.row()["imported_lines"], 0)

    def test_registration_idempotent(self):
        first = self.register()
        second = self.register()

        self.assertEqual(
            first.source_id,
            second.source_id
        )

        self.assertFalse(second.created)

        self.assertEqual(
            self.db.execute("""
                SELECT COUNT(*) FROM source_files
            """).fetchone()[0],
            1
        )

    def test_metadata_preserved(self):
        source = self.source()
        self.register()
        row = self.row()

        for name in (
            "relative_path",
            "sensor_type",
            "log_date",
            "size_bytes",
            "mtime_ns"
        ):
            self.assertEqual(
                row[name],
                getattr(source, name)
            )

    def test_fingerprint(self):
        expected = hashlib.sha256(
            b"sample\n"
        ).hexdigest()

        self.assertEqual(
            fingerprint_source(self.source()),
            expected
        )

    def test_empty_fingerprint(self):
        self.path.write_bytes(b"")

        self.assertEqual(
            fingerprint_source(self.source()),
            hashlib.sha256(b"").hexdigest()
        )

    def test_growth_detected(self):
        source = self.source()

        with self.path.open("ab") as stream:
            stream.write(b"extra\n")

        with self.assertRaises(SourceChangedError):
            fingerprint_source(source)

    def test_truncation_detected(self):
        source = self.source()
        self.path.write_bytes(b"")

        with self.assertRaises(SourceChangedError):
            fingerprint_source(source)

    def test_replacement_detected(self):
        source = self.source()

        replacement = self.path.with_suffix(".new")
        replacement.write_bytes(b"sample\n")

        os.utime(
            replacement,
            ns=(source.mtime_ns, source.mtime_ns)
        )

        replacement.replace(self.path)

        with self.assertRaises(SourceChangedError):
            fingerprint_source(source)

    def test_symlink_rejected(self):
        source = self.source()
        target = self.path.with_suffix(".other")

        self.path.rename(target)
        self.path.symlink_to(target)

        with self.assertRaises(OSError):
            fingerprint_source(source)

    def test_size_change_registration(self):
        self.register()
        self.path.write_bytes(b"longer sample\n")

        result = self.register()

        self.assertEqual(result.status, "changed")
        self.assertEqual(self.row()["size_bytes"], 7)

    def test_mtime_change_registration(self):
        self.register()
        source = self.source()

        os.utime(
            self.path,
            ns=(
                source.mtime_ns,
                source.mtime_ns + 1000000000
            )
        )

        self.assertEqual(
            self.register().status,
            "changed"
        )

    def test_checkpoint_preserved(self):
        self.register()

        self.db.execute("""
            UPDATE source_files
            SET imported_bytes = 7,
                imported_lines = 1,
                valid_records = 1,
                import_status = 'partial'
        """)

        self.path.write_bytes(b"changed data\n")

        self.register()

        row = self.row()

        self.assertEqual(row["imported_bytes"], 7)
        self.assertEqual(row["imported_lines"], 1)
        self.assertEqual(row["valid_records"], 1)
        self.assertEqual(row["import_status"], "changed")

    def test_partial_status_preserved(self):
        self.register()

        self.db.execute("""
            UPDATE source_files
            SET import_status = 'partial'
        """)

        self.assertEqual(
            self.register().status,
            "partial"
        )

    def test_complete_status_preserved(self):
        self.register()

        self.db.execute("""
            UPDATE source_files
            SET import_status = 'complete'
        """)

        self.assertEqual(
            self.register().status,
            "complete"
        )

    def test_changed_status_latched(self):
        self.register()

        self.db.execute("""
            UPDATE source_files
            SET import_status = 'changed'
        """)

        self.assertEqual(
            self.register().status,
            "changed"
        )

    def test_establish_fingerprint(self):
        result = self.register()

        self.assertTrue(
            verify_fingerprint(
                self.db,
                result.source_id,
                self.source()
            )
        )

        self.assertEqual(
            self.row()["sha256"],
            hashlib.sha256(b"sample\n").hexdigest()
        )

    def test_repeated_fingerprint(self):
        result = self.register()

        for _ in range(2):
            self.assertTrue(
                verify_fingerprint(
                    self.db,
                    result.source_id,
                    self.source()
                )
            )

    def test_same_size_content_change(self):
        result = self.register()
        source = self.source()

        verify_fingerprint(
            self.db,
            result.source_id,
            source
        )

        original_hash = self.row()["sha256"]

        self.path.write_bytes(b"alter!\n")

        os.utime(
            self.path,
            ns=(source.mtime_ns, source.mtime_ns)
        )

        self.assertFalse(
            verify_fingerprint(
                self.db,
                result.source_id,
                self.source()
            )
        )

        self.assertEqual(
            self.row()["import_status"],
            "changed"
        )

        self.assertEqual(
            self.row()["sha256"],
            original_hash
        )

    def test_missing_source(self):
        result = self.register()
        source = self.source()

        self.path.unlink()

        self.assertFalse(
            verify_fingerprint(
                self.db,
                result.source_id,
                source
            )
        )

        self.assertEqual(
            self.row()["import_status"],
            "changed"
        )

    def test_missing_source_id(self):
        with self.assertRaises(KeyError):
            verify_fingerprint(
                self.db, 999, self.source()
            )

    def test_wrong_source_identity(self):
        result = self.register()

        wrong = replace(
            self.source(),
            relative_path="wrong.txt"
        )

        with self.assertRaises(ValueError):
            verify_fingerprint(
                self.db,
                result.source_id,
                wrong
            )

    def test_missing_hash_with_checkpoint(self):
        result = self.register()

        self.db.execute("""
            UPDATE source_files
            SET imported_bytes = 7,
                imported_lines = 1
        """)

        with self.assertRaises(RuntimeError):
            verify_fingerprint(
                self.db,
                result.source_id,
                self.source()
            )

    def test_registration_rollback(self):
        self.register()
        self.db.rollback()

        self.assertIsNone(self.row())

    def test_registration_persistent(self):
        self.register()
        self.db.commit()

        with closing(
            connect_database(self.database)
        ) as reader:

            self.assertEqual(
                reader.execute("""
                    SELECT COUNT(*)
                    FROM source_files
                """).fetchone()[0],
                1
            )


if __name__ == "__main__":
    unittest.main()
