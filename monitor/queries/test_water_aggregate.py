"""Historical water aggregation regression tests."""

import unittest

from monitor.queries import test_water
from monitor.queries.water_aggregate import (
    query_water_aggregate,
)
from monitor.queries.time_range import (
    TimeRange,
    QueryValidationError,
)


class WaterAggregateTests(unittest.TestCase):

    def setUp(self):
        test_water.RawWaterTests.setUp(self)

    def query(
        self,
        start=100,
        end=105,
        seconds=5,
        **kwargs,
    ):
        return query_water_aggregate(
            self.path,
            TimeRange(start, end),
            seconds,
            **kwargs,
        )

    def test_valid_statistics(self):
        bucket = self.query()[0]

        self.assertEqual(bucket["sample_count"], 6)
        self.assertEqual(bucket["valid_count"], 4)
        self.assertEqual(bucket["suspect_count"], 2)
        self.assertEqual(bucket["selected_count"], 4)
        self.assertEqual(bucket["min_in"], 7.25)
        self.assertEqual(bucket["max_in"], 18.5)
        self.assertEqual(bucket["sum_centi_in"], 4066)
        self.assertAlmostEqual(bucket["average_in"], 10.165)

    def test_suspect_statistics(self):
        bucket = self.query(quality="suspect")[0]

        self.assertEqual(bucket["selected_count"], 2)
        self.assertEqual(bucket["min_in"], -0.25)
        self.assertEqual(bucket["max_in"], 32.0)
        self.assertEqual(bucket["valid_count"], 4)

    def test_all_statistics(self):
        bucket = self.query(quality="all")[0]

        self.assertEqual(bucket["selected_count"], 6)
        self.assertEqual(bucket["min_in"], -0.25)
        self.assertEqual(bucket["max_in"], 32.0)

    def test_first_and_last(self):
        bucket = self.query()[0]

        self.assertEqual(bucket["first_in"], 7.25)
        self.assertEqual(bucket["last_in"], 18.5)
        self.assertEqual(bucket["first_sample_epoch"], 100)
        self.assertEqual(bucket["last_sample_epoch"], 104)

    def test_duplicate_timestamps(self):
        bucket = self.query(
            start=101,
            end=102,
            seconds=1,
        )[0]

        self.assertEqual(bucket["sample_count"], 2)
        self.assertEqual(bucket["min_in"], 7.41)
        self.assertEqual(bucket["max_in"], 7.50)
        self.assertEqual(
            bucket["largest_internal_gap_seconds"], 0
        )

    def test_missing_bucket(self):
        bucket = self.query(
            start=200,
            end=205,
        )[0]

        self.assertEqual(bucket["sample_count"], 0)
        self.assertEqual(bucket["coverage_status"], "missing")
        self.assertIsNone(bucket["average_in"])
        self.assertIsNone(bucket["min_in"])
        self.assertIsNone(bucket["max_in"])

    def test_filtered_bucket_not_missing(self):
        bucket = self.query(
            start=102,
            end=104,
        )[0]

        self.assertEqual(bucket["sample_count"], 2)
        self.assertEqual(bucket["selected_count"], 0)
        self.assertEqual(bucket["coverage_status"], "observed")
        self.assertIsNone(bucket["average_in"])

    def test_partial_boundaries(self):
        buckets = self.query(
            start=101,
            end=104,
            seconds=2,
        )

        self.assertEqual(len(buckets), 2)
        self.assertEqual(buckets[0]["start_epoch"], 101)
        self.assertEqual(buckets[0]["end_epoch"], 102)
        self.assertEqual(buckets[1]["end_epoch"], 104)

    def test_exclusive_end(self):
        self.assertEqual(
            self.query()[0]["sample_count"], 6
        )

    def test_internal_gap(self):
        bucket = self.query()[0]

        self.assertEqual(
            bucket["largest_internal_gap_seconds"], 1
        )

    def test_point_limit(self):
        with self.assertRaises(QueryValidationError):
            self.query(seconds=1, max_points=4)

    def test_invalid_duration(self):
        for seconds in (0, -1, True, 1.5):
            with self.assertRaises(QueryValidationError):
                self.query(seconds=seconds)

    def test_invalid_quality(self):
        with self.assertRaises(QueryValidationError):
            self.query(quality="unknown")


if __name__ == "__main__":
    unittest.main()
