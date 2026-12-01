"""Historical timestamp consistency regression tests."""

import sqlite3
import unittest

from contextlib import closing

from monitor.queries import test_water

from monitor.queries.time_range import (
    TimeRange,
    parse_timestamp,
    QueryValidationError,
)

from monitor.queries.water import query_raw_water

from monitor.queries.water_aggregate import (
    query_water_aggregate,
)


class TimestampConsistencyTests(unittest.TestCase):

    def setUp(self):
        test_water.RawWaterTests.setUp(self)

        with closing(sqlite3.connect(self.path)) as db, db:
            db.executemany("""
                INSERT INTO water_samples
                VALUES (?, ?, ?, ?)
            """, [
                (10, 102, "ambiguous", 1000),
                (11, 103, "unresolved", 1100),
                (12, 104, "invalid", 1200),
            ])

    def test_raw_excludes_unresolved(self):
        rows = query_raw_water(
            self.path,
            TimeRange(100, 105),
            quality="all",
        )

        self.assertEqual(len(rows), 6)

        self.assertTrue(all(
            r["time_quality"] == "resolved"
            for r in rows
        ))

    def test_raw_aggregate_consistency(self):
        for quality in ("valid", "suspect", "all"):
            with self.subTest(quality=quality):
                interval = TimeRange(100, 105)

                raw = query_raw_water(
                    self.path,
                    interval,
                    quality=quality,
                )

                buckets = query_water_aggregate(
                    self.path,
                    interval,
                    5,
                    quality=quality,
                )

                self.assertEqual(
                    len(raw),
                    sum(
                        b["selected_count"]
                        for b in buckets
                    ),
                )


class OffsetValidationTests(unittest.TestCase):

    def test_invalid_offset_minutes(self):
        for offset in ("+00:60", "-05:99", "+12:75"):
            with self.subTest(offset=offset):
                with self.assertRaises(QueryValidationError):
                    parse_timestamp(
                        "2026-12-01T12:00:00" + offset
                    )

    def test_invalid_offset_hours(self):
        for offset in ("+24:00", "-25:00"):
            with self.subTest(offset=offset):
                with self.assertRaises(QueryValidationError):
                    parse_timestamp(
                        "2026-12-01T12:00:00" + offset
                    )

    def test_valid_offset(self):
        self.assertEqual(
            parse_timestamp(
                "2026-12-01T12:00:00-05:00"
            ),
            parse_timestamp(
                "2026-12-01T17:00:00Z"
            ),
        )

    def test_valid_fractional_hour_offset(self):
        self.assertEqual(
            parse_timestamp(
                "2026-12-01T12:00:00+05:30"
            ),
            parse_timestamp(
                "2026-12-01T06:30:00Z"
            ),
        )


if __name__ == "__main__":
    unittest.main()
