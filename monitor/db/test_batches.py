from contextlib import closing
from datetime import date
from pathlib import Path
from tempfile import TemporaryDirectory
import sqlite3
import unittest

from monitor.db.discovery import discover_files

from monitor.db.initialize import (
    initialize_database,
    connect_database
)

from monitor.db.sources import (
    register_source,
    verify_fingerprint
)

from monitor.db.batches import (
    get_checkpoint,
    insert_batch,
    CheckpointError
)


WATER1 = (
    b'2020-01-01 12:00:00 water height: 10.48" '
    b'sump run time: 100.00s sump cycles: 15\n'
)

WATER2 = (
    b'2020-01-01 12:00:05 water height: 7.25" '
    b'sump run time: 107.25s sump cycles: 16\n'
)

ENVIRONMENT = (
    b'2020-01-01 12:00:00 '
    b'temperature: 62.78F humidity: 21.2%\n'
)

BAD = b"\x00malformed record\n"


class BatchTests(unittest.TestCase):

    def setUp(self):

        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.root = Path(self.temp.name)
        self.database = self.root / "test.db"

        initialize_database(self.database)

        self.db = connect_database(
            self.database,
            readonly=False
        )

        self.addCleanup(self.db.close)

    def prepare(
        self,
        records,
        sensor="water",
        fingerprint=True
    ):

        filename = (
            "sump_distance.txt"
            if sensor == "water"
            else "temp_humidity.txt"
        )

        logs = self.root / "logs"
        path = logs / "2020-01-01" / filename

        path.parent.mkdir(
            parents=True, exist_ok=True
        )

        path.write_bytes(b"".join(records))

        source = discover_files(
            logs,
            today=date(2026, 12, 1)
        )[0]

        with self.db:

            result = register_source(
                self.db, source
            )

            if fingerprint:

                self.assertTrue(
                    verify_fingerprint(
                        self.db,
                        result.source_id,
                        source
                    )
                )

        self.source_id = result.source_id

        return self.checkpoint()

    def checkpoint(self):
        return get_checkpoint(
            self.db, self.source_id
        )

    def count(self, table):
        return self.db.execute(
            f"SELECT COUNT(*) FROM {table}"
        ).fetchone()[0]

    def test_single_water_record(self):

        cp = self.prepare([WATER1])

        result = insert_batch(
            self.db, cp, [WATER1]
        )

        self.assertEqual(result.valid_records, 1)
        self.assertTrue(result.complete)
        self.assertEqual(self.count("water_samples"), 1)

    def test_water_values(self):

        cp = self.prepare([WATER1])
        insert_batch(self.db, cp, [WATER1])

        row = self.db.execute("""
            SELECT water_height_centi_in,
                   runtime_ms, cycle_count
            FROM water_samples
        """).fetchone()

        self.assertEqual(
            tuple(row),
            (1048, 100000, 15)
        )

    def test_environment_values(self):

        cp = self.prepare(
            [ENVIRONMENT],
            sensor="environment"
        )

        insert_batch(
            self.db, cp, [ENVIRONMENT]
        )

        row = self.db.execute("""
            SELECT temperature_centi_f,
                   humidity_centi_pct
            FROM environment_samples
        """).fetchone()

        self.assertEqual(
            tuple(row),
            (6278, 2120)
        )

    def test_multiple_records(self):

        records = [WATER1, WATER2]
        cp = self.prepare(records)

        result = insert_batch(
            self.db, cp, records
        )

        self.assertEqual(result.records, 2)
        self.assertEqual(result.valid_records, 2)
        self.assertEqual(result.invalid_records, 0)

    def test_partial_batch(self):

        cp = self.prepare([WATER1, WATER2])

        result = insert_batch(
            self.db, cp, [WATER1]
        )

        self.assertFalse(result.complete)

        current = self.checkpoint()

        self.assertEqual(current.status, "partial")
        self.assertEqual(
            current.imported_bytes, len(WATER1)
        )

        self.assertEqual(current.imported_lines, 1)

    def test_resume_second_batch(self):

        cp = self.prepare([WATER1, WATER2])

        insert_batch(self.db, cp, [WATER1])

        result = insert_batch(
            self.db,
            self.checkpoint(),
            [WATER2]
        )

        self.assertTrue(result.complete)

        current = self.checkpoint()

        self.assertEqual(current.status, "complete")
        self.assertEqual(current.valid_records, 2)
        self.assertEqual(current.imported_lines, 2)

    def test_source_offsets(self):

        records = [WATER1, WATER2]
        cp = self.prepare(records)

        insert_batch(self.db, cp, records)

        rows = self.db.execute("""
            SELECT source_offset, source_line
            FROM water_samples
            ORDER BY source_offset
        """).fetchall()

        self.assertEqual(
            [tuple(row) for row in rows],
            [(0, 1), (len(WATER1), 2)]
        )

    def test_malformed_record_preserved(self):

        records = [WATER1, BAD, WATER2]
        cp = self.prepare(records)

        result = insert_batch(
            self.db, cp, records
        )

        self.assertEqual(result.valid_records, 2)
        self.assertEqual(result.invalid_records, 1)

        row = self.db.execute("""
            SELECT source_offset,
                   source_line,
                   raw_record
            FROM import_errors
        """).fetchone()

        self.assertEqual(
            tuple(row),
            (len(WATER1), 2, BAD)
        )

    def test_all_invalid_records(self):

        cp = self.prepare([BAD, BAD])

        result = insert_batch(
            self.db, cp, [BAD, BAD]
        )

        self.assertTrue(result.complete)
        self.assertEqual(result.valid_records, 0)
        self.assertEqual(result.invalid_records, 2)
        self.assertEqual(self.count("import_errors"), 2)

    def test_duplicate_timestamp_preserved(self):

        cp = self.prepare([WATER1, WATER1])

        insert_batch(
            self.db, cp, [WATER1, WATER1]
        )

        self.assertEqual(self.count("water_samples"), 2)

    def test_stale_checkpoint_rejected(self):

        cp = self.prepare([WATER1, WATER2])

        insert_batch(self.db, cp, [WATER1])

        with self.assertRaises(CheckpointError):
            insert_batch(self.db, cp, [WATER1])

        self.assertEqual(self.count("water_samples"), 1)

    def test_complete_source_rejected(self):

        cp = self.prepare([WATER1])

        insert_batch(self.db, cp, [WATER1])

        with self.assertRaises(CheckpointError):
            insert_batch(
                self.db,
                self.checkpoint(),
                []
            )

    def test_missing_fingerprint_rejected(self):

        cp = self.prepare(
            [WATER1],
            fingerprint=False
        )

        with self.assertRaises(CheckpointError):
            insert_batch(self.db, cp, [WATER1])

    def test_changed_source_rejected(self):

        self.prepare([WATER1])

        with self.db:
            self.db.execute("""
                UPDATE source_files
                SET import_status = 'changed'
            """)

        with self.assertRaises(CheckpointError):
            insert_batch(
                self.db,
                self.checkpoint(),
                [WATER1]
            )

    def test_batch_exceeds_source_size(self):

        cp = self.prepare([WATER1])

        with self.assertRaises(CheckpointError):
            insert_batch(
                self.db, cp, [WATER1, WATER2]
            )

        self.assertEqual(self.count("water_samples"), 0)

    def test_empty_batch_rejected(self):

        cp = self.prepare([WATER1])

        with self.assertRaises(CheckpointError):
            insert_batch(self.db, cp, [])

    def test_empty_file_completed(self):

        cp = self.prepare([])

        result = insert_batch(self.db, cp, [])

        self.assertTrue(result.complete)
        self.assertEqual(
            self.checkpoint().status,
            "complete"
        )

    def test_final_record_without_newline(self):

        raw = WATER1.rstrip(b"\n")
        cp = self.prepare([raw])

        result = insert_batch(
            self.db, cp, [raw]
        )

        self.assertTrue(result.complete)
        self.assertEqual(result.valid_records, 1)

    def test_incomplete_record_rejected(self):

        cp = self.prepare([WATER1])

        with self.assertRaises(CheckpointError):
            insert_batch(
                self.db, cp, [WATER1[:20]]
            )

    def test_multiple_physical_lines_rejected(self):

        cp = self.prepare([WATER1, WATER2])

        with self.assertRaises(ValueError):
            insert_batch(
                self.db, cp, [WATER1 + WATER2]
            )

    def test_active_transaction_rejected(self):

        cp = self.prepare([WATER1])

        self.db.execute("BEGIN")

        try:

            with self.assertRaises(CheckpointError):
                insert_batch(
                    self.db, cp, [WATER1]
                )

        finally:
            self.db.rollback()

    def test_insert_failure_rolls_back_batch(self):

        cp = self.prepare([WATER1, WATER2])

        self.db.executescript("""
            CREATE TRIGGER fail_second_record
            BEFORE INSERT ON water_samples
            WHEN NEW.source_line = 2
            BEGIN
                SELECT RAISE(ABORT, 'test failure');
            END;
        """)

        with self.assertRaises(sqlite3.IntegrityError):
            insert_batch(
                self.db, cp, [WATER1, WATER2]
            )

        self.assertEqual(self.count("water_samples"), 0)
        self.assertEqual(self.checkpoint(), cp)

    def test_checkpoint_failure_rolls_back_records(self):

        cp = self.prepare([WATER1, BAD])

        self.db.executescript("""
            CREATE TRIGGER fail_checkpoint
            BEFORE UPDATE ON source_files
            BEGIN
                SELECT RAISE(ABORT, 'test failure');
            END;
        """)

        with self.assertRaises(sqlite3.IntegrityError):
            insert_batch(
                self.db, cp, [WATER1, BAD]
            )

        self.assertEqual(self.count("water_samples"), 0)
        self.assertEqual(self.count("import_errors"), 0)
        self.assertEqual(self.checkpoint(), cp)

    def test_committed_checkpoint_persistent(self):

        cp = self.prepare([WATER1])

        insert_batch(self.db, cp, [WATER1])

        with closing(
            connect_database(self.database)
        ) as reader:

            current = get_checkpoint(
                reader, self.source_id
            )

            self.assertEqual(current.valid_records, 1)
            self.assertEqual(current.status, "complete")

    def test_missing_source(self):

        with self.assertRaises(KeyError):
            get_checkpoint(self.db, 999)

    def test_inconsistent_checkpoint(self):

        self.prepare([WATER1])

        with self.db:
            self.db.execute("""
                UPDATE source_files
                SET imported_lines = 1
            """)

        with self.assertRaises(CheckpointError):
            self.checkpoint()


if __name__ == "__main__":
    unittest.main()
