"""Regression tests for forecast database ingestion."""

import gzip
import hashlib
import json
import sqlite3
import tempfile
import unittest

from pathlib import Path
from unittest.mock import patch

from monitor.weather import import_forecast as importer


class ForecastImportTests(unittest.TestCase):

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.root = Path(self.temp.name)
        self.archive = self.root / "archive"
        self.archive.mkdir()

        self.journal = self.root / "forecast.jsonl"

        self.db = sqlite3.connect(":memory:")
        self.addCleanup(self.db.close)

        self.db.executescript(
            Path("monitor/weather/schema.sql").read_text()
        )

        for name, value in (
            ("ROOT", self.root),
            ("ARCHIVE", self.archive),
            ("JOURNAL", self.journal),
        ):
            patcher = patch.object(importer, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def fixture(self):
        return {
            "properties": {
                "gridId": "LMK",
                "gridX": 91,
                "gridY": 71,
                "updateTime": "2026-12-01T19:00:00Z",
                "validTimes": (
                    "2026-12-01T20:00:00Z/PT12H"
                ),
                "quantitativePrecipitation": {
                    "uom": "wmoUnit:mm",
                    "values": [
                        {
                            "validTime": (
                                "2026-12-01T20:00:00Z/PT6H"
                            ),
                            "value": 12.7,
                        },
                        {
                            "validTime": (
                                "2026-12-02T02:00:00Z/PT6H"
                            ),
                            "value": 0,
                        },
                    ],
                },
            },
        }

    def write_archive(self, data=None):
        if data is None:
            data = self.fixture()

        raw = json.dumps(data).encode()
        digest = hashlib.sha256(raw).hexdigest()

        path = self.archive / f"test-{digest}.json.gz"
        path.write_bytes(gzip.compress(raw))

        return path, digest

    def count(self, table):
        return self.db.execute(
            f"SELECT COUNT(*) FROM {table}"
        ).fetchone()[0]

    def event(self, digest, **changes):
        event = {
            "retrieved_at": "2026-12-01T22:00:00Z",
            "status": "ok",
            "duplicate": False,
            "sha256": digest,
        }

        event.update(changes)
        return event

    def write_event(self, event):
        with self.journal.open("a") as stream:
            stream.write(json.dumps(event) + "\n")

    def test_valid_archive(self):
        path, digest = self.write_archive()
        importer.import_archive(self.db, path)

        self.assertEqual(self.count("forecast_runs"), 1)
        self.assertEqual(self.count("forecast_intervals"), 2)
        self.assertEqual(self.count("weather_sources"), 1)

        total = self.db.execute("""
            SELECT SUM(numeric_value)
            FROM forecast_intervals
        """).fetchone()[0]

        self.assertAlmostEqual(total, 12.7)

    def test_duplicate_archive(self):
        path, _ = self.write_archive()

        importer.import_archive(self.db, path)
        importer.import_archive(self.db, path)

        self.assertEqual(self.count("forecast_runs"), 1)
        self.assertEqual(self.count("forecast_intervals"), 2)

    def test_revised_forecast(self):
        first, _ = self.write_archive()

        data = self.fixture()
        data["properties"]["updateTime"] = (
            "2026-12-01T20:00:00Z"
        )

        second, _ = self.write_archive(data)

        importer.import_archive(self.db, first)
        importer.import_archive(self.db, second)

        self.assertEqual(self.count("forecast_runs"), 2)
        self.assertEqual(self.count("forecast_intervals"), 4)

    def test_invalid_checksum(self):
        path, _ = self.write_archive()

        bad = path.with_name("invalid.json.gz")
        path.rename(bad)

        with self.assertRaises(ValueError):
            importer.import_archive(self.db, bad)

        self.assertEqual(self.count("forecast_runs"), 0)

    def test_invalid_interval_rollback(self):
        data = self.fixture()

        data["properties"][
            "quantitativePrecipitation"
        ]["values"][1]["validTime"] = "invalid"

        path, _ = self.write_archive(data)

        with self.assertRaises(ValueError):
            importer.import_archive(self.db, path)

        for table in (
            "forecast_runs",
            "forecast_intervals",
            "weather_sources",
            "weather_locations",
        ):
            self.assertEqual(self.count(table), 0)

    def test_missing_value(self):
        data = self.fixture()

        data["properties"][
            "quantitativePrecipitation"
        ]["values"][0]["value"] = None

        path, _ = self.write_archive(data)
        importer.import_archive(self.db, path)

        value = self.db.execute("""
            SELECT numeric_value
            FROM forecast_intervals
            WHERE ordinal = 0
        """).fetchone()[0]

        self.assertIsNone(value)

    def test_structured_value(self):
        data = self.fixture()
        value = [{"weather": "rain"}]

        data["properties"]["weather"] = {
            "values": [{
                "validTime": (
                    "2026-12-01T20:00:00Z/PT6H"
                ),
                "value": value,
            }],
        }

        path, _ = self.write_archive(data)
        importer.import_archive(self.db, path)

        numeric, raw = self.db.execute("""
            SELECT numeric_value, raw_value_json
            FROM forecast_intervals
            WHERE variable = 'weather'
        """).fetchone()

        self.assertIsNone(numeric)
        self.assertEqual(json.loads(raw), value)

    def test_duplicate_journal(self):
        path, digest = self.write_archive()
        importer.import_archive(self.db, path)

        self.write_event(self.event(digest))

        importer.import_journal(self.db)
        importer.import_journal(self.db)

        self.assertEqual(
            self.count("forecast_acquisitions"), 1
        )

    def test_failed_acquisition(self):
        self.write_event(
            self.event(
                None,
                status="error",
                error="Simulated timeout",
            )
        )

        importer.import_journal(self.db)

        run_id, status = self.db.execute("""
            SELECT forecast_run_id, retrieval_status
            FROM forecast_acquisitions
        """).fetchone()

        self.assertIsNone(run_id)
        self.assertEqual(status, "error")

    def test_unlinked_acquisition(self):
        path, digest = self.write_archive()
        self.write_event(self.event(digest))

        importer.import_journal(self.db)

        self.assertEqual(
            self.count("forecast_acquisitions"), 0
        )

        importer.import_archive(self.db, path)
        importer.import_journal(self.db)

        self.assertEqual(
            self.count("forecast_acquisitions"), 1
        )

    def test_incomplete_journal_line(self):
        path, digest = self.write_archive()
        importer.import_archive(self.db, path)

        self.write_event(self.event(digest))

        with self.journal.open("a") as stream:
            stream.write('{"status":')

        importer.import_journal(self.db)

        self.assertEqual(
            self.count("forecast_acquisitions"), 1
        )


if __name__ == "__main__":
    unittest.main()
