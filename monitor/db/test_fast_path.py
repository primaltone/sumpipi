"""Compare optimized and reference reconstruction."""

from dataclasses import asdict
import random
import unittest

from monitor.db.activity_writer import reconstruct_database
from monitor.db.test_activity_writer import ActivityWriterTests
from monitor.db.resolutions import ResolutionError


class FastPathTests(ActivityWriterTests):

    def compare_runs(self):

        reference = reconstruct_database(
            self.db,
            fast_path=False
        )

        optimized = reconstruct_database(
            self.db,
            fast_path=True
        )

        def normalize(result):
            values = asdict(result)
            values.pop("run_id")
            values.pop("elapsed_seconds")
            return values

        self.assertEqual(
            normalize(reference),
            normalize(optimized)
        )

        queries = [
            """
            SELECT
                segment_number,
                first_sample_id,
                last_sample_id,
                status
            FROM counter_segments
            WHERE run_id = ?
            ORDER BY segment_number
            """,
            """
            SELECT
                s.segment_number,
                a.previous_sample_id,
                a.current_sample_id,
                a.cycle_count,
                a.runtime_ms,
                a.status,
                a.flags_json
            FROM pump_activity AS a
            JOIN counter_segments AS s
              ON s.id = a.segment_id
            WHERE a.run_id = ?
            ORDER BY a.id
            """,
            """
            SELECT
                s.segment_number,
                d.previous_sample_id,
                d.current_sample_id,
                d.kind,
                d.flags_json,
                d.notes
            FROM counter_discontinuities AS d
            JOIN counter_segments AS s
              ON s.id = d.segment_id
            WHERE d.run_id = ?
            ORDER BY d.id
            """,
            """
            SELECT status, notes
            FROM reconstruction_runs
            WHERE id = ?
            """
        ]

        for query in queries:

            expected = [
                tuple(row)
                for row in self.db.execute(
                    query, (reference.run_id,)
                )
            ]

            actual = [
                tuple(row)
                for row in self.db.execute(
                    query, (optimized.run_id,)
                )
            ]

            self.assertEqual(expected, actual)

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

        return optimized

    def test_fast_empty(self):
        self.compare_runs()

    def test_fast_unchanged(self):
        self.load([(100, 700000)] * 50)
        result = self.compare_runs()
        self.assertEqual(result.observations, 50)
        self.assertEqual(result.accepted_cycles, 0)

    def test_fast_immediate_predecessor(self):
        self.load([
            (100, 700000),
            (100, 700000),
            (100, 700000),
            (101, 707000),
            (101, 707000)
        ])

        result = self.compare_runs()

        row = self.db.execute("""
            SELECT previous_sample_id,
                   current_sample_id
            FROM pump_activity
            WHERE run_id = ?
        """, (result.run_id,)).fetchone()

        self.assertEqual(tuple(row), (3, 4))

    def test_fast_restoration(self):
        self.load([
            (100, 700000),
            (101, 707000),
            (101, 707000),
            (0, 0),
            (0, 0),
            (0, 0),
            (101, 707000),
            (101, 707000),
            (102, 714000)
        ])

        result = self.compare_runs()
        self.assertEqual(result.accepted_cycles, 2)
        self.assertEqual(result.discontinuities, 2)

    def test_fast_pending_reset(self):
        self.load([
            (100, 700000),
            (0, 0),
            (0, 0),
            (1, 7000),
            (1, 7000),
            (2, 14000),
            (2, 14000)
        ])

        result = self.compare_runs()
        self.assertEqual(result.provisional_cycles, 2)

    def test_fast_suspended(self):
        self.load([
            (100, 700000),
            (101, 700000),
            (101, 700000),
            (102, 714000),
            (102, 714000)
        ])

        result = self.compare_runs()
        self.assertEqual(result.status, "partial")
        self.assertEqual(result.accepted_cycles, 0)

    def test_fast_timestamp_flags(self):
        self.load([
            (100, 700000),
            (100, 700000),
            (101, 707000),
            (101, 707000),
            (102, 714000),
            (102, 714000),
            (103, 721000)
        ])

        self.db.execute("""
            UPDATE water_samples
            SET timestamp_utc = NULL,
                time_quality = 'ambiguous'
            WHERE id = 2
        """)

        self.db.execute("""
            UPDATE water_samples
            SET timestamp_utc = 1577854900
            WHERE id = 4
        """)

        self.db.execute("""
            UPDATE water_samples
            SET timestamp_utc = 1577854806
            WHERE id = 6
        """)

        self.db.commit()

        self.compare_runs()

    def test_fast_source_gap(self):
        self.load([
            (100, 700000),
            (100, 700000),
            (101, 707000)
        ])

        self.db.execute("""
            UPDATE water_samples
            SET source_line = 5
            WHERE id = 3
        """)

        self.db.commit()
        self.compare_runs()

    def test_fast_overflow_counters(self):
        self.load([
            (100, 700000),
            (100, 700000),
            (101, 707000)
        ])

        base = 1 << 63

        for sample_id, delta in (
            (1, 0), (2, 0), (3, 1)
        ):
            self.db.execute("""
                UPDATE water_samples
                SET cycle_count = NULL,
                    cycles_overflow_text = ?
                WHERE id = ?
            """, (
                str(base + delta),
                sample_id
            ))

        self.db.commit()

        result = self.compare_runs()
        self.assertEqual(result.accepted_cycles, 1)

    def test_fast_invalid_overflow_not_skipped(self):
        self.load([
            (100, 700000),
            (100, 700000)
        ])

        self.db.execute("""
            UPDATE water_samples
            SET cycle_count = NULL,
                cycles_overflow_text = ?
            WHERE id = 2
        """, (str(1 << 64),))

        self.db.commit()

        for fast in (False, True):
            with self.assertRaises(ValueError):
                reconstruct_database(
                    self.db,
                    fast_path=fast
                )

        self.assertEqual(
            self.count("reconstruction_runs"), 0
        )

    def test_fast_resolution_not_bypassed(self):
        self.load([
            (100, 700000),
            (100, 700000)
        ])

        resolutions = {
            ("2020-01-01/sump_distance.txt", 100): {}
        }

        for fast in (False, True):
            with self.assertRaises(ResolutionError):
                reconstruct_database(
                    self.db,
                    resolutions=resolutions,
                    fast_path=fast
                )

        self.assertEqual(
            self.count("reconstruction_runs"), 0
        )

    def test_fast_randomized_activity(self):
        rng = random.Random(20261201)

        cycles = 100
        runtime = 700000
        pairs = []

        for _ in range(500):

            if rng.random() < 0.15:
                increment = rng.randint(1, 3)
                cycles += increment
                runtime += increment * rng.randint(
                    4000, 12000
                )

            pairs.append((cycles, runtime))

        self.load(pairs)
        self.compare_runs()


if __name__ == "__main__":
    unittest.main()
