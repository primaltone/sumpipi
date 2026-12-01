"""Tests for SumpPi database schema and connections."""

import sqlite3
import tempfile
import unittest
from pathlib import Path

from monitor.db.initialize import (
    connect_database,
    initialize_database,
    SCHEMA_VERSION
)


class DatabaseTests(unittest.TestCase):

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()

        self.path = (
            Path(self.directory.name) / "test.db"
        )

        initialize_database(self.path)

        self.db = connect_database(
            self.path,
            readonly=False
        )

        self.addCleanup(self.directory.cleanup)
        self.addCleanup(self.db.close)

        with self.db:
            self.db.execute("""
                INSERT INTO source_files (
                    id, relative_path, sensor_type,
                    log_date, size_bytes, mtime_ns
                )
                VALUES (
                    1,
                    '2019-06-18/sump_distance.txt',
                    'water',
                    '2019-06-18',
                    10000,
                    123456789
                )
            """)

    def insert_water(self, **changes):
        values = {
            "source_file_id": 1,
            "source_offset": 0,
            "source_line": 1,
            "timestamp_raw": "2019-06-18 12:59:44",
            "timestamp_local": "2019-06-18 12:59:44",
            "water_height_centi_in": 768,
            "runtime_ms": 280000000,
            "cycle_count": 40520
        }

        values.update(changes)

        columns = ", ".join(values)
        placeholders = ", ".join(
            "?" for _ in values
        )

        return self.db.execute(
            f"INSERT INTO water_samples "
            f"({columns}) VALUES ({placeholders})",
            tuple(values.values())
        )

    def test_schema_version(self):
        version = self.db.execute(
            "SELECT MAX(version) FROM schema_version"
        ).fetchone()[0]

        self.assertEqual(version, SCHEMA_VERSION)

    def test_wal(self):
        mode = self.db.execute(
            "PRAGMA journal_mode"
        ).fetchone()[0]

        self.assertEqual(mode, "wal")

    def test_foreign_keys_enabled(self):
        enabled = self.db.execute(
            "PRAGMA foreign_keys"
        ).fetchone()[0]

        self.assertEqual(enabled, 1)

    def test_integrity(self):
        result = self.db.execute(
            "PRAGMA integrity_check"
        ).fetchone()[0]

        self.assertEqual(result, "ok")

    def test_existing_database_protected(self):
        with self.assertRaises(FileExistsError):
            initialize_database(self.path)

    def test_missing_database_not_created(self):
        path = self.path.with_name("missing.db")

        with self.assertRaises(sqlite3.OperationalError):
            connect_database(path, readonly=False)

        self.assertFalse(path.exists())

    def test_readonly_default(self):
        reader = connect_database(self.path)

        try:
            with self.assertRaises(
                sqlite3.OperationalError
            ):
                reader.execute("DELETE FROM source_files")
        finally:
            reader.close()

    def test_readonly_query(self):
        reader = connect_database(self.path)

        try:
            count = reader.execute(
                "SELECT COUNT(*) FROM source_files"
            ).fetchone()[0]

            self.assertEqual(count, 1)
        finally:
            reader.close()

    def test_water_view_units(self):
        self.insert_water()

        row = self.db.execute(
            "SELECT * FROM v_water"
        ).fetchone()

        self.assertAlmostEqual(
            row["water_height_in"], 7.68
        )

        self.assertEqual(
            row["runtime_seconds"], 280000.0
        )

        self.assertEqual(row["cycle_count"], 40520)

    def test_duplicate_timestamp_allowed(self):
        self.insert_water()

        self.insert_water(
            source_offset=100,
            source_line=2
        )

        count = self.db.execute(
            "SELECT COUNT(*) FROM water_samples"
        ).fetchone()[0]

        self.assertEqual(count, 2)

    def test_duplicate_source_offset_rejected(self):
        self.insert_water()

        with self.assertRaises(sqlite3.IntegrityError):
            self.insert_water()

    def test_invalid_foreign_key_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.insert_water(source_file_id=999)

    def test_negative_runtime_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.insert_water(runtime_ms=-1)

    def test_negative_cycle_count_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.insert_water(cycle_count=-1)

    def test_invalid_integer_type_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.insert_water(
                water_height_centi_in="invalid"
            )

    def test_suspect_water_preserved(self):
        self.insert_water(
            water_height_centi_in=3400
        )

        height = self.db.execute(
            "SELECT water_height_in FROM v_water"
        ).fetchone()[0]

        self.assertEqual(height, 34.0)

    def test_negative_water_preserved(self):
        self.insert_water(
            water_height_centi_in=-25
        )

        height = self.db.execute(
            "SELECT water_height_in FROM v_water"
        ).fetchone()[0]

        self.assertEqual(height, -0.25)

    def test_ambiguous_timestamp_preserved(self):
        self.insert_water(
            timestamp_raw="2020-11-01 01:30:00",
            timestamp_local="2020-11-01 01:30:00",
            timestamp_utc=None,
            time_quality="ambiguous"
        )

        row = self.db.execute(
            "SELECT * FROM water_samples"
        ).fetchone()

        self.assertIsNone(row["timestamp_utc"])
        self.assertEqual(
            row["time_quality"], "ambiguous"
        )

    def test_unsigned_counter_preserved(self):
        maximum = "18446744073709551615"

        self.insert_water(
            cycle_count=None,
            cycles_overflow_text=maximum
        )

        row = self.db.execute(
            "SELECT * FROM water_samples"
        ).fetchone()

        self.assertIsNone(row["cycle_count"])
        self.assertEqual(
            row["cycles_overflow_text"], maximum
        )

    def test_missing_counter_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.insert_water(cycle_count=None)

    def test_dual_counter_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.insert_water(
                cycles_overflow_text="123"
            )

    def test_environment_view(self):
        self.db.execute("""
            INSERT INTO source_files (
                id, relative_path, sensor_type,
                log_date, size_bytes, mtime_ns
            )
            VALUES (
                2,
                '2019-06-18/temp_humidity.txt',
                'environment',
                '2019-06-18',
                10000,
                123456789
            )
        """)

        self.db.execute("""
            INSERT INTO environment_samples (
                source_file_id, source_offset,
                source_line, timestamp_raw,
                timestamp_local, temperature_centi_f,
                humidity_centi_pct
            )
            VALUES (
                2, 0, 1,
                '2019-06-18 12:00:00',
                '2019-06-18 12:00:00',
                6278, 4560
            )
        """)

        row = self.db.execute(
            "SELECT * FROM v_environment"
        ).fetchone()

        self.assertAlmostEqual(
            row["temperature_f"], 62.78
        )

        self.assertAlmostEqual(
            row["humidity_pct"], 45.60
        )

    def test_import_error_preserves_bytes(self):
        raw = b"malformed record\xff\n"

        self.db.execute("""
            INSERT INTO import_errors (
                source_file_id, source_offset,
                source_line, error_type, raw_record
            )
            VALUES (1, 0, 1, 'invalid', ?)
        """, (raw,))

        result = self.db.execute(
            "SELECT raw_record FROM import_errors"
        ).fetchone()[0]

        self.assertEqual(result, raw)

    def test_checkpoint_beyond_file_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.db.execute("""
                UPDATE source_files
                SET imported_bytes = 10001
                WHERE id = 1
            """)

    def test_transaction_rollback(self):
        with self.assertRaises(RuntimeError):
            with self.db:
                self.insert_water()
                raise RuntimeError("Simulated interruption")

        count = self.db.execute(
            "SELECT COUNT(*) FROM water_samples"
        ).fetchone()[0]

        self.assertEqual(count, 0)

    def test_unsupported_schema_rejected(self):
        with self.db:
            self.db.execute("""
                INSERT INTO schema_version (
                    version, description
                )
                VALUES (999, 'Unsupported test version')
            """)

        with self.assertRaises(RuntimeError):
            connect_database(self.path)


if __name__ == "__main__":
    unittest.main()
