"""Optimized query equivalence regression tests."""

import sqlite3
import unittest

from contextlib import closing
from pathlib import Path

from monitor.summary import test_builder
from monitor.summary.builder import build_day
from monitor.summary.query import (
    merge_interval,
    format_bucket,
    complete_coverage,
    compatible,
)

from monitor.summary.water import WaterSummary

from monitor.queries.water_aggregate import (
    new_bucket,
    add_sample,
    finalize_bucket,
)

import time


class OptimizedQueryTests(unittest.TestCase):

    def setUp(self):
        test_builder.SummaryBuilderTests.setUp(self)
        build_day(self.raw, self.db, 0)

    def reference(self, start, end, quality):
        bucket = new_bucket(start, end)

        for row in self.raw.execute("""
            SELECT timestamp_utc, water_height_centi_in
            FROM water_samples
            WHERE timestamp_utc >= ?
              AND timestamp_utc < ?
              AND time_quality = 'resolved'
            ORDER BY timestamp_utc, id
        """, (start, end)):
            add_sample(
                bucket,
                row["timestamp_utc"],
                row["water_height_centi_in"],
                quality,
            )

        return finalize_bucket(bucket)

    def verify(self, start, end):
        merged = merge_interval(
            self.raw,
            self.db,
            start,
            end,
            time.monotonic() + 5,
        )

        for quality in ("valid", "suspect", "all"):
            with self.subTest(quality=quality):
                self.assertEqual(
                    format_bucket(
                        start, end, merged, quality
                    ),
                    self.reference(start, end, quality),
                )

    def test_minute(self):
        self.verify(0, 60)

    def test_hour(self):
        self.verify(0, 3600)

    def test_day(self):
        self.verify(0, 86400)

    def test_partial_minute(self):
        self.verify(9, 11)

    def test_partial_hour(self):
        self.verify(10, 3602)

    def test_mixed_resolution(self):
        self.verify(11, 7201)

    def test_missing_interval(self):
        self.verify(8000, 9000)

    def test_complete_coverage(self):
        self.assertTrue(
            complete_coverage(self.db, 0, 86400)
        )

    def test_incomplete_coverage(self):
        self.assertFalse(
            complete_coverage(self.db, 0, 86401)
        )

    def test_empty_completed_day(self):
        build_day(self.raw, self.db, 172800)

        self.assertTrue(complete_coverage(
            self.db, 172800, 259200
        ))

    def test_summary_trailing_uncovered_day(self):
        self.verify(0, 86460)

    def test_summary_leading_uncovered_day(self):
        build_day(self.raw, self.db, 86400)
        self.db.execute("""
            DELETE FROM water_build_checkpoint
            WHERE day_start_epoch = 0
        """)
        self.verify(0, 172800)

    def test_summary_internal_uncovered_day(self):
        build_day(self.raw, self.db, 172800)
        self.verify(0, 259200)

    def test_summary_partial_day_boundary(self):
        self.verify(86383, 86417)

    def test_summary_no_completed_days(self):
        self.verify(86400, 172800)

    def test_compatible_metadata(self):
        self.assertTrue(compatible(self.db))

    def test_incompatible_metadata(self):
        self.db.execute("""
            UPDATE summary_metadata
            SET value = 'invalid'
            WHERE key = 'algorithm_version'
        """)

        self.assertFalse(compatible(self.db))


if __name__ == "__main__":
    unittest.main()
