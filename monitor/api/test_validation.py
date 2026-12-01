"""Historical request and time-range regression tests."""

import unittest

from werkzeug.datastructures import MultiDict

from monitor.api.app import create_app
from monitor.api.errors import APIError
from monitor.api.validation import parse_historical_request

from monitor.queries.time_range import (
    TimeRange,
    QueryValidationError,
    parse_timestamp,
    bucket_count,
    select_resolution,
)


class TimeRangeTests(unittest.TestCase):

    def test_equivalent_offsets(self):
        self.assertEqual(
            parse_timestamp("2026-12-01T12:00:00-05:00"),
            parse_timestamp("2026-12-01T17:00:00Z"),
        )

    def test_naive_timestamp_rejected(self):
        with self.assertRaises(QueryValidationError):
            parse_timestamp("2026-12-01T12:00:00")

    def test_invalid_timestamp(self):
        with self.assertRaises(QueryValidationError):
            parse_timestamp("2026-02-30T12:00:00Z")

    def test_spring_dst(self):
        interval = TimeRange.parse(
            "2026-03-08T00:00:00-05:00",
            "2026-03-09T00:00:00-04:00",
        )
        self.assertEqual(
            interval.duration_seconds, 23 * 3600
        )

    def test_fall_dst(self):
        interval = TimeRange.parse(
            "2026-11-01T00:00:00-04:00",
            "2026-11-02T00:00:00-05:00",
        )
        self.assertEqual(
            interval.duration_seconds, 25 * 3600
        )

    def test_repeated_local_hour(self):
        first = parse_timestamp(
            "2026-11-01T01:30:00-04:00"
        )
        second = parse_timestamp(
            "2026-11-01T01:30:00-05:00"
        )
        self.assertEqual(second - first, 3600)

    def test_invalid_range(self):
        for start, end in ((100, 100), (200, 100)):
            with self.assertRaises(QueryValidationError):
                TimeRange(start, end)

    def test_bucket_alignment(self):
        self.assertEqual(
            bucket_count(TimeRange(59, 61), 60),
            2,
        )

    def test_exclusive_end(self):
        self.assertEqual(
            bucket_count(TimeRange(0, 60), 60),
            1,
        )

    def test_automatic_resolution(self):
        self.assertEqual(
            select_resolution(
                TimeRange(0, 7 * 86400),
                "auto",
                1000,
            ),
            ("15m", 900),
        )

    def test_explicit_resolution_limit(self):
        with self.assertRaises(QueryValidationError):
            select_resolution(
                TimeRange(0, 86400),
                "1s",
                1000,
            )

    def test_raw_resolution(self):
        self.assertEqual(
            select_resolution(
                TimeRange(0, 60), "raw", 1000
            ),
            ("raw", None),
        )

    def test_unknown_resolution(self):
        with self.assertRaises(QueryValidationError):
            select_resolution(
                TimeRange(0, 60), "invalid", 1000
            )


class RequestValidationTests(unittest.TestCase):

    def setUp(self):
        self.app = create_app({"TESTING": True})
        self.context = self.app.app_context()
        self.context.push()
        self.addCleanup(self.context.pop)

        self.args = MultiDict({
            "start": "2026-11-23T00:00:00-05:00",
            "end": "2026-11-30T00:00:00-05:00",
        })

    def test_defaults(self):
        result = parse_historical_request(self.args)

        self.assertEqual(result.max_points, 1000)
        self.assertEqual(result.resolution, "15m")
        self.assertEqual(result.quality, "valid")

    def test_missing_start(self):
        del self.args["start"]

        with self.assertRaises(APIError):
            parse_historical_request(self.args)

    def test_duplicate_parameter(self):
        self.args.add("start", self.args["start"])

        with self.assertRaises(APIError):
            parse_historical_request(self.args)

    def test_unknown_parameter(self):
        self.args["unexpected"] = "value"

        with self.assertRaises(APIError):
            parse_historical_request(self.args)

    def test_invalid_point_limits(self):
        for value in (
            "0", "-1", "5001", "abc", "1.5", ""
        ):
            with self.subTest(value=value):
                self.args["max_points"] = value

                with self.assertRaises(APIError):
                    parse_historical_request(self.args)

    def test_maximum_point_limit(self):
        self.args["max_points"] = "5000"

        self.assertEqual(
            parse_historical_request(
                self.args
            ).max_points,
            5000,
        )

    def test_invalid_quality(self):
        self.args["quality"] = "unknown"

        with self.assertRaises(APIError):
            parse_historical_request(self.args)

    def test_quality_all(self):
        self.args["quality"] = "all"

        self.assertEqual(
            parse_historical_request(
                self.args
            ).quality,
            "all",
        )


if __name__ == "__main__":
    unittest.main()
