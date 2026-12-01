"""Persistent reconstruction regression tests."""

from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from monitor.db.initialize import (
    initialize_database,
    connect_database,
)

from monitor.db.activity_writer import (
    reconstruct_database,
)


class ActivityWriterTests(unittest.TestCase):

    def setUp(self):

        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)

        path = Path(temp.name) / "test.db"

        initialize_database(path)

        self.db = connect_database(
            path,
            readonly=False
        )

        self.addCleanup(self.db.close)

    def load(self, pairs, *, status="complete"):

        cursor = self.db.execute("""
            INSERT INTO source_files (
                relative_path,
                sensor_type,
                log_date,
                size_bytes,
                mtime_ns,
                imported_lines,
                valid_records,
                import_status
            )
            VALUES (
                '2020-01-01/sump_distance.txt',
                'water',
                '2020-01-01',
                100000,
                1,
                ?,
                ?,
                ?
            )
        """, (
            len(pairs),
            len(pairs),
            status
        ))

        source_id = cursor.lastrowid

        for index, (cycles, runtime) in enumerate(pairs):

            timestamp = (
                f"2020-01-01 00:00:{index:02d}"
            )

            self.db.execute("""
                INSERT INTO water_samples (
                    source_file_id,
                    source_offset,
                    source_line,
                    timestamp_raw,
                    timestamp_local,
                    timestamp_utc,
                    time_quality,
                    water_height_centi_in,
                    runtime_ms,
                    cycle_count
                )
                VALUES (
                    ?, ?, ?, ?, ?, ?,
                    'resolved', 1048, ?, ?
                )
            """, (
                source_id,
                index * 100,
                index + 1,
                timestamp,
                timestamp,
                1577854800 + index,
                runtime,
                cycles
            ))

        self.db.commit()

    def count(self, table):

        return self.db.execute(
            f"SELECT COUNT(*) FROM {table}"
        ).fetchone()[0]

    def test_empty_database(self):

        result = reconstruct_database(self.db)

        self.assertEqual(result.status, "partial")
        self.assertEqual(result.observations, 0)
        self.assertEqual(result.segments, 0)

    def test_baseline_excluded(self):

        self.load([
            (2, 7230),
            (2, 7230),
            (2, 7230),
        ])

        result = reconstruct_database(self.db)

        self.assertEqual(result.observations, 3)
        self.assertEqual(result.accepted_cycles, 0)
        self.assertEqual(result.segments, 1)
        self.assertEqual(self.count("pump_activity"), 0)

    def test_single_cycle(self):

        self.load([
            (100, 700000),
            (101, 707000),
        ])

        result = reconstruct_database(self.db)

        self.assertEqual(result.accepted_cycles, 1)
        self.assertEqual(result.accepted_runtime_ms, 7000)
        self.assertEqual(self.count("v_pump_events"), 1)

    def test_multiple_cycles(self):

        self.load([
            (100, 700000),
            (103, 721000),
        ])

        result = reconstruct_database(self.db)

        self.assertEqual(result.accepted_cycles, 3)
        self.assertEqual(result.activity_records, 1)

        self.assertEqual(
            self.count("v_pump_activity_intervals"),
            1
        )

        self.assertEqual(self.count("v_pump_events"), 0)

    def test_unchanged_not_persisted(self):

        self.load([(100, 700000)] * 20)

        result = reconstruct_database(self.db)

        self.assertEqual(result.observations, 20)
        self.assertEqual(result.activity_records, 0)

    def test_temporary_reset_and_restoration(self):

        self.load([
            (100, 700000),
            (101, 707000),
            (0, 0),
            (0, 0),
            (101, 707000),
            (102, 714000),
        ])

        result = reconstruct_database(self.db)

        self.assertEqual(result.accepted_cycles, 2)
        self.assertEqual(result.accepted_runtime_ms, 14000)
        self.assertEqual(result.discontinuities, 2)
        self.assertEqual(result.segments, 3)
        self.assertEqual(result.status, "complete")

        kinds = [
            row[0] for row in self.db.execute("""
                SELECT kind
                FROM counter_discontinuities
                ORDER BY id
            """)
        ]

        self.assertEqual(
            kinds,
            ["reset", "restoration"]
        )

    def test_pending_reset_activity(self):

        self.load([
            (100, 700000),
            (0, 0),
            (1, 7000),
            (2, 14000),
        ])

        result = reconstruct_database(self.db)

        self.assertEqual(result.accepted_cycles, 0)
        self.assertEqual(result.provisional_cycles, 2)
        self.assertEqual(result.provisional_runtime_ms, 14000)
        self.assertEqual(result.status, "partial")

        statuses = {
            row[0] for row in self.db.execute(
                "SELECT status FROM pump_activity"
            )
        }

        self.assertEqual(statuses, {"provisional"})

    def test_inconsistent_counters_suspend(self):

        self.load([
            (100, 700000),
            (101, 700000),
            (102, 714000),
        ])

        result = reconstruct_database(self.db)

        self.assertEqual(result.status, "partial")
        self.assertEqual(result.discontinuities, 1)
        self.assertEqual(result.accepted_cycles, 0)

    def test_nonzero_decrease(self):

        self.load([
            (100, 700000),
            (90, 630000),
        ])

        result = reconstruct_database(self.db)

        self.assertEqual(result.status, "partial")

        kind = self.db.execute("""
            SELECT kind FROM counter_discontinuities
        """).fetchone()[0]

        self.assertEqual(kind, "nonzero_decrease")

    def test_partial_source_excluded(self):

        self.load([
            (100, 700000),
            (101, 707000),
        ], status="partial")

        result = reconstruct_database(self.db)

        self.assertEqual(result.observations, 0)
        self.assertEqual(result.status, "partial")

    def test_segment_endpoints(self):

        self.load([
            (100, 700000),
            (101, 707000),
            (0, 0),
            (1, 7000),
        ])

        reconstruct_database(self.db)

        endpoints = [
            tuple(row) for row in self.db.execute("""
                SELECT first_sample_id,
                       last_sample_id
                FROM counter_segments
                ORDER BY segment_number
            """)
        ]

        self.assertEqual(endpoints, [(1, 2), (3, 4)])

    def test_long_cycle_flag(self):

        self.load([
            (100, 700000),
            (101, 820000),
        ])

        reconstruct_database(self.db)

        flags = self.db.execute("""
            SELECT flags_json FROM pump_activity
        """).fetchone()[0]

        self.assertIn("long_cycle_candidate", flags)

    def test_repeated_runs_separate(self):

        self.load([
            (100, 700000),
            (101, 707000),
        ])

        first = reconstruct_database(self.db)
        second = reconstruct_database(self.db)

        self.assertNotEqual(first.run_id, second.run_id)
        self.assertEqual(first.accepted_cycles, 1)
        self.assertEqual(second.accepted_cycles, 1)
        self.assertEqual(self.count("pump_activity"), 2)

    def test_transaction_ownership(self):

        self.db.execute("BEGIN")

        with self.assertRaises(RuntimeError):
            reconstruct_database(self.db)

        self.assertTrue(self.db.in_transaction)
        self.db.rollback()

    def test_atomic_rollback(self):

        self.load([
            (100, 700000),
            (101, 707000),
            (102, 714000),
        ])

        self.db.execute("""
            CREATE TRIGGER force_failure
            BEFORE INSERT ON pump_activity
            WHEN NEW.current_sample_id = 3
            BEGIN
                SELECT RAISE(ABORT, 'Test failure');
            END
        """)

        with self.assertRaises(Exception):
            reconstruct_database(self.db)

        self.assertEqual(self.count("reconstruction_runs"), 0)
        self.assertEqual(self.count("counter_segments"), 0)
        self.assertEqual(self.count("pump_activity"), 0)
        self.assertEqual(self.count("water_samples"), 3)
        self.assertFalse(self.db.in_transaction)

    def test_database_integrity(self):

        self.load([
            (100, 700000),
            (101, 707000),
            (0, 0),
            (101, 707000),
            (102, 714000),
        ])

        reconstruct_database(self.db)

        self.assertEqual(
            self.db.execute(
                "PRAGMA integrity_check"
            ).fetchone()[0],
            "ok"
        )

        self.assertEqual(
            self.db.execute(
                "PRAGMA foreign_key_check"
            ).fetchall(),
            []
        )


if __name__ == "__main__":
    unittest.main()
