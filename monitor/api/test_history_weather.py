"""Environment, pump and weather API regression tests."""

import sqlite3
import unittest

from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory

from monitor.api.app import create_app


class HistoryWeatherTests(unittest.TestCase):

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        self.weather = (
            Path(directory.name) / "weather.db"
        )

        with closing(sqlite3.connect(
            self.weather
        )) as db, db:

            db.executescript(
                Path("monitor/weather/schema.sql").read_text()
            )

            db.executescript(
                Path("monitor/weather/views.sql").read_text()
            )

            db.execute("PRAGMA user_version=1")

            db.execute("""
                INSERT INTO weather_locations (
                    provider, location_key,
                    location_type, name
                )
                VALUES (
                    'NOAA', 'USW00093820',
                    'station', 'Test station'
                )
            """)

            db.execute("""
                INSERT INTO weather_locations (
                    provider, location_key,
                    location_type, name
                )
                VALUES (
                    'NWS', 'LMK/91,71',
                    'grid', 'Test grid'
                )
            """)

            db.execute("""
                INSERT INTO weather_sources (
                    location_id, dataset, relative_path,
                    sha256, size_bytes, imported_at_utc,
                    parser_version
                )
                VALUES (
                    1, 'noaa-daily', 'test.csv',
                    'test-hash', 100,
                    '2026-01-01T00:00:00Z', 'test'
                )
            """)

            db.execute("""
                INSERT INTO daily_observations (
                    source_id, source_row,
                    observation_date,
                    precipitation_mm,
                    temperature_min_c,
                    temperature_max_c,
                    raw_json
                )
                VALUES (
                    1, 2, '2025-01-01',
                    25.4, 0, 20, '{}'
                )
            """)

        self.app = create_app({
            "TESTING": True,
            "WEATHER_DATABASE": self.weather,
        })

        self.client = self.app.test_client()

    def test_weather_units(self):
        response = self.client.get(
            "/api/v1/weather/history",
            query_string={
                "start": "2025-01-01",
                "end": "2025-01-02",
            },
        )

        self.assertEqual(response.status_code, 200)

        point = response.json["points"][0]

        self.assertAlmostEqual(
            point["precipitation_inches"], 1
        )

        self.assertEqual(point["temperature_min_f"], 32)
        self.assertEqual(point["temperature_max_f"], 68)

    def test_missing_weather_day(self):
        response = self.client.get(
            "/api/v1/weather/history",
            query_string={
                "start": "2025-01-01",
                "end": "2025-01-03",
            },
        )

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json["missing_days"], 1)

        point = response.json["points"][1]

        self.assertEqual(
            point["coverage_status"], "missing"
        )

        self.assertIsNone(point["precipitation_inches"])

    def test_invalid_date(self):
        response = self.client.get(
            "/api/v1/weather/history"
            "?start=20250101&end=2025-01-02"
        )

        self.assertEqual(response.status_code, 400)

    def test_invalid_range(self):
        response = self.client.get(
            "/api/v1/weather/history"
            "?start=2025-01-02&end=2025-01-01"
        )

        self.assertEqual(response.status_code, 400)

    def test_duplicate_parameter(self):
        response = self.client.get(
            "/api/v1/weather/history"
            "?start=2025-01-01&start=2025-01-02"
            "&end=2025-01-03"
        )

        self.assertEqual(response.status_code, 400)

    def test_forecast_unavailable(self):
        response = self.client.get(
            "/api/v1/weather/forecast"
        )

        self.assertEqual(response.status_code, 200)

        self.assertEqual(
            response.json["status"], "unavailable"
        )

    def test_weather_not_configured(self):
        client = create_app({
            "TESTING": True,
            "WEATHER_DATABASE": None,
        }).test_client()

        response = client.get(
            "/api/v1/weather/forecast"
        )

        self.assertEqual(response.status_code, 503)

    def test_environment_missing_parameters(self):
        response = self.client.get(
            "/api/v1/environment"
        )

        self.assertEqual(response.status_code, 400)

    def test_environment_quality_invalid_rejected(self):
        response = self.client.get(
            "/api/v1/environment"
            "?start=2025-01-01T00:00:00Z"
            "&end=2025-01-02T00:00:00Z"
            "&quality=unsupported"
        )

        self.assertEqual(response.status_code, 400)
        self.assertEqual(
            response.json["error"]["code"],
            "invalid_parameter",
        )

    def test_pump_missing_parameters(self):
        response = self.client.get(
            "/api/v1/pump/activity"
        )

        self.assertEqual(response.status_code, 400)


if __name__ == "__main__":
    unittest.main()
