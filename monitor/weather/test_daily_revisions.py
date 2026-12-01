"""Daily weather observation revision tests."""

import csv
import sqlite3
import tempfile
import unittest

from pathlib import Path
from unittest.mock import patch

from monitor.weather import import_daily as importer


class DailyRevisionTests(unittest.TestCase):

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.root = Path(self.temp.name)

        self.db = sqlite3.connect(":memory:")
        self.addCleanup(self.db.close)

        self.db.executescript(
            Path("monitor/weather/schema.sql").read_text()
        )

        self.db.execute("PRAGMA foreign_keys=ON")

        patcher = patch.object(
            importer, "ROOT", self.root
        )

        patcher.start()
        self.addCleanup(patcher.stop)

        self.sequence = 0

    def row(self, day="2026-11-22", rain="0.50"):
        result = {
            "STATION": importer.STATION,
            "DATE": day,
            "PRCP": rain,
            "SNOW": "0.0",
            "SNWD": "0.0",
            "TMIN": "39",
            "TMAX": "70",
        }

        for field in importer.FIELDS:
            result[field + "_ATTRIBUTES"] = ",,"

        return result

    def ingest(self, *rows):
        self.sequence += 1

        path = self.root / (
            f"source-{self.sequence:03d}.csv"
        )

        with path.open("w", newline="") as stream:
            writer = csv.DictWriter(
                stream, fieldnames=list(rows[0])
            )

            writer.writeheader()
            writer.writerows(rows)

        importer.import_file(self.db, path)

        return path

    def count(self, table="daily_observations"):
        return self.db.execute(
            f"SELECT COUNT(*) FROM {table}"
        ).fetchone()[0]

    def test_initial_observation(self):
        self.ingest(self.row())
        self.assertEqual(self.count(), 1)

    def test_unchanged_observation(self):
        self.ingest(self.row())
        self.ingest(self.row())

        self.assertEqual(self.count(), 1)
        self.assertEqual(
            self.count("weather_sources"), 2
        )

    def test_changed_measurement(self):
        self.ingest(self.row(rain="0.50"))
        self.ingest(self.row(rain="0.52"))

        self.assertEqual(self.count(), 2)

    def test_restored_measurement(self):
        self.ingest(self.row(rain="0.50"))
        self.ingest(self.row(rain="0.52"))
        self.ingest(self.row(rain="0.50"))

        self.assertEqual(self.count(), 3)

    def test_changed_attributes(self):
        row = self.row()
        self.ingest(row)

        row["PRCP_ATTRIBUTES"] = ",,X"
        self.ingest(row)

        self.assertEqual(self.count(), 2)

    def test_equivalent_numeric_format(self):
        self.ingest(self.row(rain="0.50"))
        self.ingest(self.row(rain="0.500"))

        self.assertEqual(self.count(), 1)

    def test_new_date(self):
        self.ingest(self.row())
        self.ingest(
            self.row(day="2026-11-23")
        )

        self.assertEqual(self.count(), 2)

    def test_missing_measurement(self):
        self.ingest(self.row(rain=""))
        self.ingest(self.row(rain=""))

        self.assertEqual(self.count(), 1)

        self.ingest(self.row(rain="0.00"))

        self.assertEqual(self.count(), 2)

    def test_rolling_window(self):
        self.ingest(
            self.row(day="2026-11-21"),
            self.row(day="2026-11-22"),
        )

        self.ingest(
            self.row(day="2026-11-22"),
            self.row(day="2026-11-23"),
        )

        self.assertEqual(self.count(), 3)

    def test_identical_source(self):
        path = self.ingest(self.row())

        importer.import_file(self.db, path)

        self.assertEqual(self.count(), 1)
        self.assertEqual(
            self.count("weather_sources"), 1
        )

    def test_source_record_counts(self):
        self.ingest(self.row())
        self.ingest(self.row())

        records = self.db.execute("""
            SELECT SUM(record_count)
            FROM weather_sources
        """).fetchone()[0]

        self.assertEqual(records, 2)
        self.assertEqual(self.count(), 1)


if __name__ == "__main__":
    unittest.main()
