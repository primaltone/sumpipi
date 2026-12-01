"""Raw historical water query regression tests."""

import sqlite3
import unittest

from contextlib import closing

from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from monitor.queries.water import query_raw_water
from monitor.queries.time_range import (
    TimeRange,
    QueryValidationError,
)
from monitor.queries.database import QueryLimitError


class RawWaterTests(unittest.TestCase):

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        self.path = Path(directory.name) / "water.db"

        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("""
                CREATE TABLE water_samples (
                    id INTEGER PRIMARY KEY,
                    timestamp_utc INTEGER,
                    time_quality TEXT,
                    water_height_centi_in INTEGER
                )
            """)

            db.execute("""
                CREATE INDEX idx_water_timestamp_utc
                ON water_samples(timestamp_utc)
            """)

            db.executemany("""
                INSERT INTO water_samples VALUES (?, ?, ?, ?)
            """, [
                (1, 100, "resolved", 725),
                (2, 101, "resolved", 741),
                (3, 101, "resolved", 750),
                (4, 102, "resolved", 3200),
                (5, 103, "resolved", -25),
                (6, 104, "resolved", 1850),
                (7, 105, "resolved", 800),
                (8, None, "ambiguous", 900),
                (9, 99, "resolved", 700),
            ])

        def connect(path, readonly=True):
            self.assertTrue(readonly)

            db = sqlite3.connect(
                Path(path).as_uri() + "?mode=ro",
                uri=True,
            )

            db.row_factory = sqlite3.Row
            db.execute("PRAGMA query_only=ON")

            return db

        patcher = patch(
            "monitor.queries.database.connect_database",
            side_effect=connect,
        )

        patcher.start()
        self.addCleanup(patcher.stop)

    def query(self, **kwargs):
        return query_raw_water(
            self.path,
            TimeRange(100, 105),
            **kwargs,
        )

    def test_valid_measurements(self):
        rows = self.query()

        self.assertEqual(
            [r["sample_id"] for r in rows],
            [1, 2, 3, 6],
        )

    def test_suspect_measurements(self):
        rows = self.query(quality="suspect")

        self.assertEqual(
            [r["sample_id"] for r in rows],
            [4, 5],
        )

    def test_all_measurements(self):
        self.assertEqual(
            len(self.query(quality="all")),
            6,
        )

    def test_duplicate_timestamps(self):
        rows = self.query()

        self.assertEqual(
            rows[1]["timestamp_utc"],
            rows[2]["timestamp_utc"],
        )

        self.assertNotEqual(
            rows[1]["water_height_in"],
            rows[2]["water_height_in"],
        )

    def test_precision(self):
        self.assertEqual(
            self.query()[0]["water_height_in"],
            7.25,
        )

    def test_high_water_preserved(self):
        self.assertEqual(
            self.query()[-1]["water_height_in"],
            18.5,
        )

    def test_exclusive_end(self):
        rows = self.query(quality="all")

        self.assertTrue(
            all(r["timestamp_utc"] < 105 for r in rows)
        )

    def test_inclusive_start(self):
        self.assertEqual(
            self.query()[0]["timestamp_utc"],
            100,
        )

    def test_timestamp_quality_preserved(self):
        self.assertEqual(
            self.query()[0]["time_quality"],
            "resolved",
        )

    def test_result_limit(self):
        with self.assertRaises(QueryLimitError):
            self.query(max_points=3)

    def test_exact_result_limit(self):
        self.assertEqual(
            len(self.query(max_points=4)),
            4,
        )

    def test_invalid_quality(self):
        with self.assertRaises(QueryValidationError):
            self.query(quality="unknown")

    def test_invalid_point_limits(self):
        for limit in (0, -1, True, 5001, 1.5):
            with self.subTest(limit=limit):
                with self.assertRaises(QueryValidationError):
                    self.query(max_points=limit)

    def test_empty_range(self):
        rows = query_raw_water(
            self.path,
            TimeRange(200, 300),
        )

        self.assertEqual(rows, [])


if __name__ == "__main__":
    unittest.main()
