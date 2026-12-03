"""Regression tests for uncertain NWS forecast types."""

import unittest

from monitor.weather.classification import forecast_type


def interval(start, end, *weather):
    return {
        "start_epoch": start, "end_epoch": end,
        "raw_value_json": [{"weather": value} for value in weather],
    }


class ForecastClassificationTests(unittest.TestCase):
    def classify(self, *intervals, amount=10):
        return forecast_type({
            "start_epoch": 0, "end_epoch": 60, "precipitation_mm": amount,
        }, intervals)

    def test_rain_only_with_gap_is_rain_likely(self):
        for intervals in (
            (interval(0, 10, None), interval(10, 60, "rain_showers")),
            (interval(0, 20, "rain_showers"), interval(20, 60, None)),
            (interval(0, 20, "rain"), interval(40, 60, "drizzle")),
        ):
            with self.subTest(intervals=intervals):
                self.assertEqual(self.classify(*intervals), "rain_likely")

    def test_unidentified_or_non_rain_evidence_prevents_fallback(self):
        for other in ("snow", "freezing_rain", "unrecognized", ["unexpected"]):
            with self.subTest(other=other):
                self.assertEqual(self.classify(
                    interval(0, 20, "rain"), interval(20, 40, other),
                ), "unknown")

    def test_no_type_evidence_stays_unknown(self):
        self.assertEqual(self.classify(interval(0, 60, None)), "unknown")
        self.assertEqual(self.classify(), "unknown")

    def test_complete_coverage_keeps_existing_types(self):
        self.assertEqual(self.classify(interval(0, 60, "rain")), "rain")
        self.assertEqual(self.classify(interval(0, 60, "snow")), "snow")
        self.assertEqual(self.classify(
            interval(0, 20, "rain"), interval(20, 60, "snow"),
        ), "mixed")

    def test_missing_amount_and_reported_zero_are_unchanged(self):
        self.assertEqual(self.classify(interval(0, 60, "rain"), amount=None), "unknown")
        self.assertEqual(self.classify(interval(0, 60, "rain"), amount=0), "none")
