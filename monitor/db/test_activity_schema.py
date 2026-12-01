import sqlite3
import unittest
from pathlib import Path


DB_DIR = Path(__file__).resolve().parent


class ActivitySchemaTests(unittest.TestCase):

    def setUp(self):
        self.db = sqlite3.connect(":memory:")
        self.addCleanup(self.db.close)

        self.db.execute("PRAGMA foreign_keys=ON")

        self.db.executescript(
            (DB_DIR / "schema.sql").read_text()
        )

        self.db.executescript(
            (
                DB_DIR / "migrations/002_activity.sql"
            ).read_text()
        )

        self.db.execute("""
            INSERT INTO source_files (
                id, relative_path, sensor_type,
                log_date, size_bytes, mtime_ns
            ) VALUES (
                1, '2026-11-30/sump_distance.txt',
                'water', '2026-11-30', 1000, 1
            )
        """)

        for sample_id in range(1, 5):
            timestamp = (
                f"2026-11-30 12:00:0{sample_id}"
            )

            self.db.execute("""
                INSERT INTO water_samples (
                    id, source_file_id, source_offset,
                    source_line, timestamp_raw,
                    timestamp_local, timestamp_utc,
                    time_quality, water_height_centi_in,
                    runtime_ms, cycle_count
                ) VALUES (
                    ?, 1, ?, ?, ?, ?, ?,
                    'resolved', 1048, ?, ?
                )
            """, (
                sample_id,
                sample_id * 100,
                sample_id,
                timestamp,
                timestamp,
                1796058000 + sample_id,
                sample_id * 7000,
                sample_id
            ))

        self.db.execute("""
            INSERT INTO reconstruction_runs (
                id, algorithm_version
            ) VALUES (1, 'test-v1'), (2, 'test-v2')
        """)

        self.db.execute("""
            INSERT INTO counter_segments (
                id, run_id, segment_number,
                first_sample_id, status
            ) VALUES
                (1, 1, 1, 1, 'initial'),
                (2, 2, 1, 1, 'initial')
        """)

    def activity(
        self,
        *,
        run=1,
        segment=1,
        previous=1,
        current=2,
        cycles=1,
        runtime=7000,
        status="accepted",
        flags="[]"
    ):
        self.db.execute("""
            INSERT INTO pump_activity (
                run_id, segment_id,
                previous_sample_id, current_sample_id,
                cycle_count, runtime_ms,
                status, flags_json
            ) VALUES (?, ?, ?, ?, ?, ?, ?, ?)
        """, (
            run, segment, previous, current,
            cycles, runtime, status, flags
        ))

    def scalar(self, sql):
        return self.db.execute(sql).fetchone()[0]

    def test_schema_version(self):
        self.assertEqual(
            self.scalar(
                "SELECT MAX(version) FROM schema_version"
            ),
            2
        )

    def test_integrity(self):
        self.assertEqual(
            self.scalar("PRAGMA integrity_check"),
            "ok"
        )

        self.assertEqual(
            self.db.execute(
                "PRAGMA foreign_key_check"
            ).fetchall(),
            []
        )

    def test_single_cycle_view(self):
        self.activity()

        self.assertEqual(
            self.scalar(
                "SELECT COUNT(*) FROM v_pump_events"
            ),
            1
        )

        self.assertEqual(
            self.scalar(
                "SELECT runtime_seconds FROM v_pump_events"
            ),
            7.0
        )

    def test_aggregate_view(self):
        self.activity(cycles=3, runtime=21000)

        self.assertEqual(
            self.scalar(
                "SELECT COUNT(*) FROM v_pump_events"
            ),
            0
        )

        self.assertEqual(
            self.scalar("""
                SELECT cycle_count
                FROM v_pump_activity_intervals
            """),
            3
        )

    def test_views_do_not_overlap(self):
        self.activity()

        self.activity(
            previous=2,
            current=3,
            cycles=2,
            runtime=14000
        )

        self.assertEqual(
            self.scalar("""
                SELECT COUNT(*)
                FROM v_pump_events AS e
                JOIN v_pump_activity_intervals AS a
                    ON e.id = a.id
            """),
            0
        )

    def test_totals(self):
        self.activity()

        self.activity(
            previous=2,
            current=3,
            cycles=2,
            runtime=14000
        )

        self.assertEqual(
            self.scalar("""
                SELECT completed_cycles
                FROM v_reconstruction_totals
            """),
            3
        )

        self.assertEqual(
            self.scalar("""
                SELECT runtime_ms
                FROM v_reconstruction_totals
            """),
            21000
        )

    def test_status_totals_separate(self):
        self.activity()

        self.activity(
            previous=2,
            current=3,
            status="provisional"
        )

        self.assertEqual(
            self.scalar("""
                SELECT completed_cycles
                FROM v_reconstruction_totals
                WHERE status = 'accepted'
            """),
            1
        )

        self.assertEqual(
            self.scalar("""
                SELECT completed_cycles
                FROM v_reconstruction_totals
                WHERE status = 'provisional'
            """),
            1
        )

    def test_duplicate_activity_rejected(self):
        self.activity()

        with self.assertRaises(sqlite3.IntegrityError):
            self.activity()

    def test_separate_reconstruction_runs(self):
        self.activity()
        self.activity(run=2, segment=2)

        self.assertEqual(
            self.scalar("""
                SELECT COUNT(*)
                FROM v_reconstruction_totals
            """),
            2
        )

    def test_cross_run_segment_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.activity(run=2, segment=1)

    def test_missing_sample_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.activity(current=999)

    def test_same_sample_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.activity(previous=2, current=2)

    def test_invalid_cycle_count(self):
        for value in (0, -1):
            with self.subTest(value=value):
                with self.assertRaises(
                    sqlite3.IntegrityError
                ):
                    self.activity(cycles=value)

    def test_invalid_runtime(self):
        for value in (0, -1):
            with self.subTest(value=value):
                with self.assertRaises(
                    sqlite3.IntegrityError
                ):
                    self.activity(runtime=value)

    def test_invalid_status(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.activity(status="unknown")

    def test_invalid_flags(self):
        for value in ("not-json", "{}", "123"):
            with self.subTest(value=value):
                with self.assertRaises(
                    sqlite3.IntegrityError
                ):
                    self.activity(flags=value)

    def test_valid_flags(self):
        self.activity(
            flags='["monitoring_gap","source_gap"]'
        )

        self.assertEqual(
            self.scalar("""
                SELECT json_array_length(flags_json)
                FROM pump_activity
            """),
            2
        )

    def test_discontinuity(self):
        self.db.execute("""
            INSERT INTO counter_discontinuities (
                run_id, segment_id,
                previous_sample_id, current_sample_id,
                kind
            ) VALUES (1, 1, 1, 2, 'reset')
        """)

        self.assertEqual(
            self.scalar("""
                SELECT COUNT(*)
                FROM counter_discontinuities
            """),
            1
        )

    def resolution(self, reason, evidence):
        self.db.execute("""
            INSERT INTO counter_resolutions (
                source_file_id, source_offset,
                expected_previous_cycles,
                expected_previous_runtime_ms,
                expected_current_cycles,
                expected_current_runtime_ms,
                decision, reason, evidence
            ) VALUES (
                1, 200, '67307', '470042450',
                '0', '0',
                'confirm_permanent_reset', ?, ?
            )
        """, (reason, evidence))

    def test_resolution_reason_and_evidence(self):
        self.resolution(
            "Permanent reset",
            "Subsequent historical counter progression"
        )

        self.assertEqual(
            self.scalar("""
                SELECT COUNT(*) FROM counter_resolutions
            """),
            1
        )

    def test_empty_resolution_reason_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.resolution(" ", "Historical evidence")

    def test_empty_resolution_evidence_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.resolution("Permanent reset", " ")

    def test_large_resolution_counter_preserved(self):
        self.resolution(
            "Test counter",
            "Synthetic boundary evidence"
        )

        self.db.execute("""
            UPDATE counter_resolutions
            SET expected_previous_cycles =
                '18446744073709551615'
        """)

        self.assertEqual(
            self.scalar("""
                SELECT expected_previous_cycles
                FROM counter_resolutions
            """),
            "18446744073709551615"
        )


    def prepare_resolution(self):
        self.resolution(
            "Permanent reset",
            "Historical evidence"
        )

        self.db.execute("""
            INSERT INTO counter_discontinuities (
                id, run_id, segment_id,
                previous_sample_id, current_sample_id,
                kind
            ) VALUES (1, 1, 1, 1, 2, 'reset')
        """)

    def test_same_run_resolution_accepted(self):
        self.prepare_resolution()

        self.db.execute("""
            INSERT INTO applied_counter_resolutions (
                run_id, resolution_id,
                discontinuity_id
            ) VALUES (1, 1, 1)
        """)

        self.assertEqual(
            self.scalar("""
                SELECT COUNT(*)
                FROM applied_counter_resolutions
            """),
            1
        )

    def test_cross_run_resolution_rejected(self):
        self.prepare_resolution()

        with self.assertRaises(sqlite3.IntegrityError):
            self.db.execute("""
                INSERT INTO applied_counter_resolutions (
                    run_id, resolution_id,
                    discontinuity_id
                ) VALUES (2, 1, 1)
            """)

    def test_duplicate_resolution_rejected(self):
        self.prepare_resolution()

        sql = """
            INSERT INTO applied_counter_resolutions (
                run_id, resolution_id,
                discontinuity_id
            ) VALUES (1, 1, 1)
        """

        self.db.execute(sql)

        with self.assertRaises(sqlite3.IntegrityError):
            self.db.execute(sql)

    def test_same_sample_discontinuity_rejected(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.db.execute("""
                INSERT INTO counter_discontinuities (
                    run_id, segment_id,
                    previous_sample_id,
                    current_sample_id, kind
                ) VALUES (1, 1, 2, 2, 'reset')
            """)


if __name__ == "__main__":
    unittest.main()
