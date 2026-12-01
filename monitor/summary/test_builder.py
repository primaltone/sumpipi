"""Persistent summary generation regression tests."""

import sqlite3
import unittest

from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory

from monitor.summary.builder import build_day
from monitor.summary.storage import (
    connect_summary,
    read_summaries,
)
from monitor.summary.water import WaterSummary


class SummaryBuilderTests(unittest.TestCase):

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        self.raw = sqlite3.connect(":memory:")
        self.raw.row_factory = sqlite3.Row
        self.addCleanup(self.raw.close)

        self.raw.execute("""
            CREATE TABLE water_samples (
                id INTEGER PRIMARY KEY,
                timestamp_utc INTEGER,
                time_quality TEXT,
                water_height_centi_in INTEGER
            )
        """)

        self.raw.executemany("""
            INSERT INTO water_samples
            VALUES (?, ?, ?, ?)
        """, [
            (1, 10, "resolved", 700),
            (2, 10, "resolved", 725),
            (3, 59, "resolved", 3200),
            (4, 60, "resolved", 1850),
            (5, 3601, "resolved", -25),
            (6, 7200, "resolved", 800),
            (7, 7201, "ambiguous", 900),
            (8, 86400, "resolved", 750),
        ])

        self.raw.commit()

        self.path = Path(directory.name) / "summary.db"
        self.db = connect_summary(self.path)
        self.addCleanup(self.db.close)

    def get(self, resolution):
        return list(read_summaries(
            self.db, resolution, 0, 86400
        ))

    def test_build(self):
        self.assertEqual(
            build_day(self.raw, self.db, 0),
            ("built", 6),
        )

        self.assertEqual(len(self.get(60)), 4)
        self.assertEqual(len(self.get(3600)), 3)
        self.assertEqual(len(self.get(86400)), 1)

    def test_quality_separation(self):
        build_day(self.raw, self.db, 0)

        daily = self.get(86400)[0][1]

        self.assertEqual(daily.observed.count, 6)
        self.assertEqual(daily.valid.count, 4)
        self.assertEqual(daily.suspect.count, 2)

        self.assertEqual(daily.valid.maximum, 1850)
        self.assertEqual(daily.suspect.maximum, 3200)
        self.assertEqual(daily.suspect.minimum, -25)

    def test_hierarchy_equivalence(self):
        build_day(self.raw, self.db, 0)

        expected = WaterSummary()

        for row in self.raw.execute("""
            SELECT timestamp_utc, water_height_centi_in
            FROM water_samples
            WHERE timestamp_utc < 86400
              AND time_quality = 'resolved'
            ORDER BY timestamp_utc, id
        """):
            expected.add(*tuple(row))

        for resolution in (60, 3600, 86400):
            merged = WaterSummary()

            for _, summary in self.get(resolution):
                merged.merge(summary)

            self.assertEqual(merged, expected)

    def test_cross_bucket_gap(self):
        build_day(self.raw, self.db, 0)

        daily = self.get(86400)[0][1]

        self.assertEqual(
            daily.observed.largest_gap, 3599
        )

    def test_resume(self):
        build_day(self.raw, self.db, 0)

        self.assertEqual(
            build_day(self.raw, self.db, 0),
            ("unchanged", 6),
        )

    def test_changed_source(self):
        build_day(self.raw, self.db, 0)

        self.raw.execute("""
            UPDATE water_samples
            SET water_height_centi_in = 1900
            WHERE id = 4
        """)

        self.raw.commit()

        self.assertEqual(
            build_day(self.raw, self.db, 0),
            ("built", 6),
        )

        self.assertEqual(
            self.get(86400)[0][1].valid.maximum,
            1900,
        )

    def test_deleted_source(self):
        build_day(self.raw, self.db, 0)

        self.raw.execute("""
            DELETE FROM water_samples
            WHERE timestamp_utc < 86400
        """)

        self.raw.commit()

        self.assertEqual(
            build_day(self.raw, self.db, 0),
            ("built", 0),
        )

        self.assertEqual(self.get(60), [])
        self.assertEqual(self.get(3600), [])
        self.assertEqual(self.get(86400), [])

    def test_empty_day(self):
        self.assertEqual(
            build_day(self.raw, self.db, 172800),
            ("built", 0),
        )

        self.assertEqual(
            build_day(self.raw, self.db, 172800),
            ("unchanged", 0),
        )

    def test_exclusive_boundary(self):
        build_day(self.raw, self.db, 0)

        self.assertEqual(
            build_day(self.raw, self.db, 86400),
            ("built", 1),
        )

    def test_transaction_rollback(self):
        from unittest.mock import patch

        build_day(self.raw, self.db, 0)

        before = self.get(86400)

        self.raw.execute("""
            UPDATE water_samples
            SET water_height_centi_in = 2000
            WHERE id = 4
        """)

        self.raw.commit()

        with patch(
            "monitor.summary.builder.write_summary",
            side_effect=RuntimeError("Injected failure"),
        ):
            with self.assertRaises(RuntimeError):
                build_day(self.raw, self.db, 0)

        self.assertEqual(self.get(86400), before)
        self.assertFalse(self.raw.in_transaction)
        self.assertFalse(self.db.in_transaction)

        self.assertEqual(
            build_day(self.raw, self.db, 0),
            ("built", 6),
        )

    def test_configuration_mismatch(self):
        self.db.execute("""
            UPDATE summary_metadata
            SET value = 'invalid'
            WHERE key = 'algorithm_version'
        """)

        self.db.commit()

        with self.assertRaises(RuntimeError):
            connect_summary(self.path)

    def test_reject_unrelated_database(self):
        path = self.path.parent / "unrelated.db"

        with closing(sqlite3.connect(path)) as db, db:
            db.execute("CREATE TABLE unrelated(id INTEGER)")

        with self.assertRaises(RuntimeError):
            connect_summary(path)

    def test_invalid_day(self):
        with self.assertRaises(ValueError):
            build_day(self.raw, self.db, 1)


if __name__ == "__main__":
    unittest.main()
