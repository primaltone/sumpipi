"""Daily weather parser tests."""

import unittest

from monitor.weather.import_daily import (
    measurement,
    is_trace,
    parse_row,
)


def fixture():
    row = {
        "STATION": "USW00093820",
        "DATE": "2025-04-03",
        "PRCP": "3.49",
        "SNOW": "0",
        "SNWD": "",
        "TMIN": "32",
        "TMAX": "68",
    }

    for key in ("PRCP", "SNOW", "SNWD", "TMIN", "TMAX"):
        row[key + "_ATTRIBUTES"] = ",,W,"

    return row


class DailyTests(unittest.TestCase):

    def test_inches_to_mm(self):
        self.assertAlmostEqual(measurement("1"), 25.4)

    def test_freezing(self):
        self.assertEqual(measurement("32", True), 0)

    def test_fahrenheit_to_celsius(self):
        self.assertEqual(measurement("68", True), 20)

    def test_missing(self):
        self.assertIsNone(measurement(""))

    def test_zero(self):
        self.assertEqual(measurement("0"), 0)

    def test_negative_temperature(self):
        self.assertEqual(measurement("-40", True), -40)

    def test_invalid_measurements(self):
        for raw in ("nan", "inf", "-1", "invalid"):
            with self.subTest(raw=raw):
                with self.assertRaises(ValueError):
                    measurement(raw)

    def test_trace(self):
        self.assertEqual(is_trace("T,,W,2400"), 1)
        self.assertEqual(is_trace(",,W,2400"), 0)

    def test_valid_record(self):
        values = parse_row(fixture())
        self.assertEqual(values[0], "2025-04-03")
        self.assertAlmostEqual(values[1], 88.646)
        self.assertIsNone(values[3])

    def test_invalid_date(self):
        row = fixture()
        row["DATE"] = "2025-02-30"

        with self.assertRaises(ValueError):
            parse_row(row)

    def test_wrong_station(self):
        row = fixture()
        row["STATION"] = "UNKNOWN"

        with self.assertRaises(ValueError):
            parse_row(row)

    def test_inverted_temperature(self):
        row = fixture()
        row["TMIN"] = "80"

        with self.assertRaises(ValueError):
            parse_row(row)


if __name__ == "__main__":
    unittest.main()
