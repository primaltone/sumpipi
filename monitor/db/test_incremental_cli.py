"""Recurring ingestion and date rotation tests."""

from datetime import date
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from monitor.db.initialize import (
    initialize_database,
    connect_database,
)
from monitor.db.incremental_cli import ingest_recent
from monitor.db.test_batches import WATER1, ENVIRONMENT


class RecentIngestionTests(unittest.TestCase):

    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.root = Path(self.temp.name)
        self.database = self.root / "recent.db"

        initialize_database(self.database)

        self.db = connect_database(
            self.database, readonly=False
        )
        self.addCleanup(lambda: self.db.close())

    def write(self, day, data=WATER1,
              filename="sump_distance.txt"):
        directory = self.root / day
        directory.mkdir(exist_ok=True)
        path = directory / filename

        with path.open("ab") as stream:
            stream.write(data)

        return path

    def run_import(self, day):
        return ingest_recent(
            self.db, self.root, "2020-01-01",
            today=date.fromisoformat(day),
        )

    def count(self):
        return self.db.execute(
            "SELECT COUNT(*) FROM water_samples"
        ).fetchone()[0]

    def test_midnight_rotation(self):
        self.write("2020-01-01")
        self.assertEqual(self.run_import("2020-01-01"), 1)

        self.write("2020-01-01")
        self.write("2020-01-02")

        self.assertEqual(self.run_import("2020-01-02"), 2)
        self.assertEqual(self.count(), 3)
        self.assertEqual(self.run_import("2020-01-02"), 0)

    def test_missed_days(self):
        for day in range(1, 5):
            self.write(f"2020-01-{day:02d}")

        self.assertEqual(self.run_import("2020-01-04"), 4)
        self.assertEqual(self.count(), 4)

    def test_future_excluded(self):
        self.write("2020-01-01")
        self.write("2020-01-02")

        self.assertEqual(self.run_import("2020-01-01"), 1)

    def test_before_cutoff_excluded(self):
        self.write("2019-12-31")
        self.write("2020-01-01")

        self.assertEqual(self.run_import("2020-01-01"), 1)

    def test_both_sensors(self):
        self.write("2020-01-01")
        self.write(
            "2020-01-01", ENVIRONMENT,
            "temp_humidity.txt"
        )

        self.assertEqual(self.run_import("2020-01-01"), 2)

    def test_missing_registered_file(self):
        path = self.write("2020-01-01")
        self.run_import("2020-01-01")
        path.unlink()

        with self.assertRaises(RuntimeError):
            self.run_import("2020-01-02")

    def test_replacement_detected(self):
        path = self.write("2020-01-01")
        self.run_import("2020-01-01")

        replacement = path.with_suffix(".new")
        replacement.write_bytes(WATER1)
        replacement.replace(path)

        with self.assertRaises(RuntimeError):
            self.run_import("2020-01-01")

    def test_restart_and_catchup(self):
        self.write("2020-01-01")
        self.run_import("2020-01-01")
        self.db.close()

        self.db = connect_database(
            self.database, readonly=False
        )

        self.write("2020-01-01")
        self.write("2020-01-03")

        self.assertEqual(self.run_import("2020-01-03"), 2)
        self.assertEqual(self.count(), 3)


if __name__ == "__main__":
    unittest.main()
