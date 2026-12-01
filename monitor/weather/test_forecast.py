"""Forecast acquisition validation tests."""

import unittest
from datetime import datetime, timedelta, timezone

from monitor.weather.forecast import validate


def fixture():
    now = datetime.now(timezone.utc)

    return {
        "properties": {
            "updateTime": now.isoformat(),
            "validTimes": f"{now.isoformat()}/PT12H",
            "gridId": "LMK",
            "gridX": 91,
            "gridY": 71,
            "quantitativePrecipitation": {
                "uom": "wmoUnit:mm",
                "values": [
                    {
                        "validTime": (
                            f"{now.isoformat()}/PT6H"
                        ),
                        "value": 2.54,
                    },
                    {
                        "validTime": (
                            f"{(now + timedelta(hours=6)).isoformat()}/PT6H"
                        ),
                        "value": 0,
                    },
                ],
            },
        },
    }


class ForecastTests(unittest.TestCase):

    def setUp(self):
        self.data = fixture()
        self.p = self.data["properties"]
        self.qpf = self.p["quantitativePrecipitation"]
        self.values = self.qpf["values"]

    def test_valid_forecast(self):
        self.assertEqual(validate(self.data), self.p)

    def test_stale_forecast(self):
        self.p["updateTime"] = (
            datetime.now(timezone.utc)
            - timedelta(hours=13)
        ).isoformat()

        with self.assertRaises(ValueError):
            validate(self.data)

    def test_future_issuance(self):
        self.p["updateTime"] = (
            datetime.now(timezone.utc)
            + timedelta(hours=1)
        ).isoformat()

        with self.assertRaises(ValueError):
            validate(self.data)

    def test_wrong_units(self):
        self.qpf["uom"] = "inches"

        with self.assertRaises(ValueError):
            validate(self.data)

    def test_empty_series(self):
        self.qpf["values"] = []

        with self.assertRaises(ValueError):
            validate(self.data)

    def test_invalid_values(self):
        for value in (
            -1, True, "2.54",
            float("nan"), float("inf")
        ):
            with self.subTest(value=value):
                self.values[0]["value"] = value

                with self.assertRaises(ValueError):
                    validate(self.data)

    def test_partial_missing_values(self):
        self.values[0]["value"] = None
        validate(self.data)

    def test_all_missing_values(self):
        for entry in self.values:
            entry["value"] = None

        with self.assertRaises(ValueError):
            validate(self.data)

    def test_all_zero_values(self):
        for entry in self.values:
            entry["value"] = 0

        validate(self.data)

    def test_overlap(self):
        self.values[1]["validTime"] = (
            self.values[0]["validTime"]
        )

        with self.assertRaises(ValueError):
            validate(self.data)

    def test_invalid_interval(self):
        self.values[0]["validTime"] = "invalid"

        with self.assertRaises(ValueError):
            validate(self.data)

    def test_invalid_declared_horizon(self):
        self.p["validTimes"] = "invalid"

        with self.assertRaises(ValueError):
            validate(self.data)

    def test_extended_horizon(self):
        self.p["validTimes"] = (
            self.p["validTimes"].replace(
                "PT12H", "PT10H"
            )
        )

        validate(self.data)

    def test_shorter_horizon(self):
        self.p["validTimes"] = (
            self.p["validTimes"].replace(
                "PT12H", "PT18H"
            )
        )

        validate(self.data)

    def test_internal_gap(self):
        now = datetime.fromisoformat(
            self.p["updateTime"]
        )

        self.values[1]["validTime"] = (
            f"{(now + timedelta(hours=8)).isoformat()}/PT6H"
        )

        validate(self.data)


if __name__ == "__main__":
    unittest.main()
