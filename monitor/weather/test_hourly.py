"""NOAA hourly parser regression tests."""

import unittest

from monitor.weather.hourly_parser import (
    HourlyHeader,
    parse_timestamp,
    parse_temperature,
    parse_precipitation,
    parse_observation,
)


def fixture():
    return {
        "STATION": "72422093820",
        "DATE": "2025-01-01T00:00:00",
        "REPORT_TYPE": "FM-15",
        "SOURCE": "7",
        "QUALITY_CONTROL": "V030",
        "TMP": "+0056,1",
        "DEW": "+0033,5",
        "AA1": "01,0000,2,1",
    }


class HourlyTests(unittest.TestCase):

    def test_timestamp(self):
        stamp = parse_timestamp("2025-01-01T00:00:00")
        self.assertEqual(
            stamp.isoformat(),
            "2025-01-01T00:00:00+00:00",
        )

    def test_invalid_timestamp(self):
        for raw in (
            "2025-02-30T00:00:00",
            "2025-01-01",
            "2025-01-01T00:00:00-05:00",
        ):
            with self.subTest(raw=raw):
                with self.assertRaises(ValueError):
                    parse_timestamp(raw)

    def test_temperature(self):
        self.assertEqual(
            parse_temperature("+0056,1"),
            (5.6, "1"),
        )

    def test_negative_temperature(self):
        self.assertEqual(
            parse_temperature("-0123,5"),
            (-12.3, "5"),
        )

    def test_missing_temperature(self):
        self.assertEqual(
            parse_temperature("+9999,9"),
            (None, "9"),
        )

    def test_empty_temperature(self):
        self.assertEqual(
            parse_temperature(""),
            (None, None),
        )

    def test_invalid_temperature(self):
        with self.assertRaises(ValueError):
            parse_temperature("invalid")

    def test_precipitation(self):
        result = parse_precipitation(
            "06,0003,3,1", 100000
        )
        self.assertEqual(result[0], 6)
        self.assertEqual(result[1], 78400)
        self.assertEqual(result[2], 100000)
        self.assertAlmostEqual(result[3], 0.3)

    def test_trace_precipitation(self):
        result = parse_precipitation(
            "01,0000,2,1", 100000
        )
        self.assertEqual(result[3], 0)
        self.assertEqual(result[6], 1)

    def test_missing_precipitation(self):
        result = parse_precipitation(
            "01,9999,1,9", 100000
        )
        self.assertIsNone(result[3])

    def test_missing_duration(self):
        result = parse_precipitation(
            "99,0010,9,1", 100000
        )
        self.assertIsNone(result[0])
        self.assertIsNone(result[1])

    def test_empty_precipitation(self):
        self.assertIsNone(
            parse_precipitation("", 100000)
        )

    def test_zero_duration(self):
        with self.assertRaises(ValueError):
            parse_precipitation(
                "00,0000,9,1", 100000
            )

    def test_invalid_precipitation(self):
        with self.assertRaises(ValueError):
            parse_precipitation("invalid", 100000)

    def test_observation(self):
        result = parse_observation(fixture())
        self.assertEqual(result[2], "FM-15")
        self.assertEqual(result[5], 5.6)
        self.assertEqual(result[7], 3.3)

    def test_wrong_station(self):
        row = fixture()
        row["STATION"] = "UNKNOWN"

        with self.assertRaises(ValueError):
            parse_observation(row)

    def test_duplicate_columns(self):
        row = fixture()
        header = list(row) + ["SOURCE"]
        values = list(row.values()) + ["7"]

        decoded = HourlyHeader(header).decode(values)
        self.assertEqual(decoded, row)

    def test_duplicate_conflict(self):
        row = fixture()
        header = list(row) + ["SOURCE"]
        values = list(row.values()) + ["4"]

        with self.assertRaises(ValueError):
            HourlyHeader(header).decode(values)

    def test_invalid_width(self):
        row = fixture()

        with self.assertRaises(ValueError):
            HourlyHeader(list(row)).decode([])

    def test_missing_header(self):
        with self.assertRaises(ValueError):
            HourlyHeader(["STATION", "DATE"])


if __name__ == "__main__":
    unittest.main()
