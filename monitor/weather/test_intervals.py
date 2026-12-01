import unittest
from datetime import timedelta

from monitor.weather.intervals import (
    parse_duration,
    parse_interval,
    analyze_coverage,
)


def entry(hour, duration="PT6H", value=0):
    return {
        "validTime": (
            f"2026-12-04T{hour:02d}:00:00+00:00/"
            f"{duration}"
        ),
        "value": value,
    }


class IntervalTests(unittest.TestCase):

    def test_six_hours(self):
        self.assertEqual(
            parse_duration("PT6H"),
            timedelta(hours=6),
        )

    def test_five_hours(self):
        self.assertEqual(
            parse_duration("PT5H"),
            timedelta(hours=5),
        )

    def test_extended_duration(self):
        self.assertEqual(
            parse_duration("P7DT12H"),
            timedelta(hours=180),
        )

    def test_minutes(self):
        self.assertEqual(
            parse_duration("PT30M"),
            timedelta(minutes=30),
        )

    def test_invalid_durations(self):
        for value in ("P", "PT", "PT0H", "P1M", "invalid"):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    parse_duration(value)

    def test_timezone_conversion(self):
        start, end = parse_interval(
            "2026-12-04T01:00:00-05:00/PT6H"
        )
        self.assertEqual(start.hour, 6)
        self.assertEqual(end.hour, 12)

    def test_missing_timezone(self):
        with self.assertRaises(ValueError):
            parse_interval(
                "2026-12-04T01:00:00/PT6H"
            )

    def test_complete_coverage(self):
        result = analyze_coverage([
            entry(0), entry(6), entry(12)
        ])
        self.assertEqual(result["coverage_percent"], 100)
        self.assertEqual(result["span_hours"], 18)
        self.assertEqual(result["gaps"], [])

    def test_gap(self):
        result = analyze_coverage([
            entry(0), entry(12)
        ])
        self.assertEqual(len(result["gaps"]), 1)
        self.assertEqual(result["gaps"][0]["seconds"], 21600)

    def test_overlap(self):
        with self.assertRaises(ValueError):
            analyze_coverage([
                entry(0), entry(3)
            ])

    def test_missing_value(self):
        result = analyze_coverage([
            entry(0), entry(6, value=None)
        ])
        self.assertEqual(result["coverage_percent"], 50)
        self.assertEqual(len(result["missing"]), 1)

    def test_zero_is_valid(self):
        result = analyze_coverage([entry(0, value=0)])
        self.assertEqual(result["coverage_percent"], 100)

    def test_out_of_order(self):
        result = analyze_coverage([
            entry(6), entry(0)
        ])
        self.assertEqual(result["coverage_percent"], 100)

    def test_empty_series(self):
        with self.assertRaises(ValueError):
            analyze_coverage([])


if __name__ == "__main__":
    unittest.main()
