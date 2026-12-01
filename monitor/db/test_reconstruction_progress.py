"""Reconstruction progress and cancellation tests."""

import unittest

from monitor.db.activity_writer import reconstruct_database
from monitor.db import test_activity_writer as fixtures


class ReconstructionProgressTests(unittest.TestCase):

    def setUp(self):
        fixture = fixtures.ActivityWriterTests()
        fixture.setUp()

        self.addCleanup(fixture.doCleanups)

        self.db = fixture.db
        self.load = fixture.load
        self.count = fixture.count

    def test_progress_start_and_finish(self):
        self.load([
            (100, 700000),
            (101, 707000),
            (102, 714000),
        ])

        reports = []

        result = reconstruct_database(
            self.db,
            progress=reports.append,
        )

        first = reports[0]
        last = reports[-1]

        self.assertEqual(first["phase"], "scanning")
        self.assertEqual(first["observations"], 0)
        self.assertEqual(first["expected_observations"], 3)

        self.assertEqual(last["phase"], "committing")
        self.assertEqual(last["observations"], 3)
        self.assertEqual(last["percent"], 100)
        self.assertEqual(last["accepted_cycles"], 2)
        self.assertEqual(last["accepted_runtime_ms"], 14000)

        self.assertEqual(result.status, "complete")

    def test_unchanged_observations(self):
        self.load([(100, 700000)] * 20)

        reports = []

        result = reconstruct_database(
            self.db,
            progress=reports.append,
        )

        self.assertEqual(result.observations, 20)
        self.assertEqual(reports[-1]["observations"], 20)
        self.assertEqual(reports[-1]["percent"], 100)
        self.assertEqual(reports[-1]["accepted_cycles"], 0)

    def test_partial_reconstruction(self):
        self.load([
            (100, 700000),
            (0, 0),
            (1, 7000),
        ])

        reports = []

        result = reconstruct_database(
            self.db,
            progress=reports.append,
        )

        self.assertEqual(result.status, "partial")
        self.assertEqual(reports[-1]["provisional_cycles"], 1)

    def test_callback_cancellation_rolls_back(self):
        self.load([
            (100, 700000),
            (101, 707000),
        ])

        def cancel(event):
            if event["phase"] == "committing":
                raise KeyboardInterrupt()

        with self.assertRaises(KeyboardInterrupt):
            reconstruct_database(
                self.db,
                progress=cancel,
            )

        self.assertEqual(self.count("reconstruction_runs"), 0)
        self.assertEqual(self.count("counter_segments"), 0)
        self.assertEqual(self.count("pump_activity"), 0)
        self.assertEqual(self.count("water_samples"), 2)
        self.assertFalse(self.db.in_transaction)

    def test_registry_count_mismatch(self):
        self.load([
            (100, 700000),
            (101, 707000),
        ])

        self.db.execute("""
            UPDATE source_files
            SET valid_records = valid_records + 1
        """)

        self.db.commit()

        with self.assertRaisesRegex(
            RuntimeError, "source registry"
        ):
            reconstruct_database(self.db)

        self.assertEqual(self.count("reconstruction_runs"), 0)
        self.assertEqual(self.count("pump_activity"), 0)
        self.assertEqual(self.count("water_samples"), 2)

    def test_invalid_interval(self):
        with self.assertRaises(ValueError):
            reconstruct_database(
                self.db,
                progress_seconds=0,
            )

    def test_empty_database(self):
        reports = []

        result = reconstruct_database(
            self.db,
            progress=reports.append,
        )

        self.assertEqual(result.status, "partial")
        self.assertEqual(reports[-1]["observations"], 0)
        self.assertIsNone(reports[-1]["percent"])


if __name__ == "__main__":
    unittest.main()
