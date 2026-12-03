"""Regression tests for dynamic historical observation bounds."""

import sqlite3
import unittest

from contextlib import contextmanager
from unittest.mock import patch

from monitor.api.dashboard import create_dashboard
from monitor.api.routes import history
from monitor.queries.history_partition import ARCHIVE_END_EPOCH


class HistoryBoundsTests(unittest.TestCase):

    def setUp(self):
        self.cutoff = ARCHIVE_END_EPOCH
        self.app = create_dashboard()
        self.app.config.update(
            TESTING=True,
            HISTORICAL_DATABASE="archive",
            RECENT_DATABASE="recent",
        )

        self.client = self.app.test_client()

        self.databases = {
            name: sqlite3.connect(":memory:")
            for name in ("archive", "recent")
        }

        for db in self.databases.values():
            self.addCleanup(db.close)

            for table in (
                "water_samples",
                "environment_samples",
            ):
                db.execute(
                    f"CREATE TABLE {table} ("
                    "timestamp_utc INTEGER, "
                    "time_quality TEXT)"
                )

                db.execute(
                    f"CREATE INDEX idx_{table}_time "
                    f"ON {table}(time_quality, timestamp_utc)"
                )

        @contextmanager
        def connection(database, timeout):
            db = self.databases[database]

            try:
                yield db
            finally:
                db.rollback()

        patcher = patch.object(
            history,
            "query_connection",
            side_effect=connection,
        )

        patcher.start()
        self.addCleanup(patcher.stop)

    def insert(self, database, table, rows):
        db = self.databases[database]

        db.executemany(
            f"INSERT INTO {table} VALUES (?, ?)",
            rows,
        )

        db.commit()

    def bounds(self, page):
        response = self.client.get(
            "/api/v1/history/bounds",
            query_string={"page": page},
        )

        self.assertEqual(response.status_code, 200)
        return response.get_json()

    def test_partition_boundaries(self):
        c = self.cutoff

        self.insert("archive", "water_samples", [
            (c - 100, "resolved"),
            (c - 1, "resolved"),
            (c + 1000, "resolved"),
        ])

        self.insert("recent", "water_samples", [
            (c - 1000, "resolved"),
            (c, "resolved"),
            (c + 100, "resolved"),
        ])

        data = self.bounds("water")

        self.assertEqual(data["status"], "ok")
        self.assertEqual(data["start_epoch"], c - 100)
        self.assertEqual(
            data["last_observation_epoch"], c + 100
        )
        self.assertEqual(data["end_epoch"], c + 101)

    def test_unresolved_and_null_timestamps(self):
        c = self.cutoff

        self.insert("archive", "water_samples", [
            (c - 1000, "ambiguous"),
            (c - 100, "resolved"),
            (None, "resolved"),
        ])

        self.insert("recent", "water_samples", [
            (c + 1000, "ambiguous"),
            (c + 10, "resolved"),
        ])

        data = self.bounds("water")

        self.assertEqual(data["start_epoch"], c - 100)
        self.assertEqual(data["end_epoch"], c + 11)

    def test_environment_independent_bounds(self):
        c = self.cutoff

        self.insert("archive", "water_samples", [
            (c - 1000, "resolved"),
        ])

        self.insert("archive", "environment_samples", [
            (c - 200, "resolved"),
        ])

        self.insert("recent", "environment_samples", [
            (c + 20, "resolved"),
        ])

        data = self.bounds("environment")

        self.assertEqual(data["start_epoch"], c - 200)
        self.assertEqual(data["end_epoch"], c + 21)

    def test_empty_history(self):
        for page in ("water", "environment", "pump"):
            with self.subTest(page=page):
                data = self.bounds(page)

                self.assertEqual(
                    data["status"], "unavailable"
                )

                self.assertNotIn("start_epoch", data)
                self.assertNotIn("end_epoch", data)

    def test_archive_only(self):
        c = self.cutoff

        self.app.config["RECENT_DATABASE"] = None

        self.insert("archive", "water_samples", [
            (c - 100, "resolved"),
            (c + 100, "resolved"),
        ])

        data = self.bounds("water")

        self.assertEqual(data["start_epoch"], c - 100)
        self.assertEqual(data["end_epoch"], c + 101)

    def test_recent_only(self):
        c = self.cutoff

        self.insert("recent", "water_samples", [
            (c, "resolved"),
            (c + 50, "resolved"),
        ])

        data = self.bounds("water")

        self.assertEqual(data["start_epoch"], c)
        self.assertEqual(data["end_epoch"], c + 51)

    def test_single_observation(self):
        c = self.cutoff

        self.insert("recent", "water_samples", [
            (c, "resolved"),
        ])

        data = self.bounds("water")

        self.assertEqual(data["start_epoch"], c)
        self.assertEqual(data["end_epoch"], c + 1)

    def test_pump_bounds_do_not_assert_coverage(self):
        c = self.cutoff

        self.insert("archive", "water_samples", [
            (c - 100, "resolved"),
        ])

        self.insert("recent", "water_samples", [
            (c + 100, "resolved"),
        ])

        data = self.bounds("pump")

        self.assertEqual(data["start_epoch"], c - 100)
        self.assertEqual(data["end_epoch"], c + 101)

        self.assertEqual(
            data["bounds_basis"],
            "counter_observations",
        )

        self.assertEqual(
            data["coverage_status"],
            "not_evaluated",
        )

    def test_invalid_parameters(self):
        for query in (
            "",
            "?page=invalid",
            "?page=water&page=pump",
            "?page=water&unexpected=1",
        ):
            with self.subTest(query=query):
                response = self.client.get(
                    "/api/v1/history/bounds" + query
                )

                self.assertEqual(
                    response.status_code, 400
                )

    def test_weather_station_and_exclusive_end(self):
        from monitor.api.routes import weather

        db = sqlite3.connect(":memory:")
        self.addCleanup(db.close)

        db.execute("""
            CREATE TABLE v_weather_daily (
                location_id INTEGER,
                observation_date TEXT
            )
        """)

        db.executemany(
            "INSERT INTO v_weather_daily VALUES (?, ?)",
            [
                (1, "2024-02-01"),
                (1, "2024-02-29"),
                (2, "2010-01-01"),
                (2, "2025-01-01"),
            ],
        )

        @contextmanager
        def connection():
            yield db

        with patch.object(
            weather,
            "weather_connection",
            side_effect=connection,
        ), patch.object(
            weather,
            "get_location",
            return_value={"id": 1},
        ):
            data = self.bounds("weather")

        self.assertEqual(
            data["start_date"], "2024-02-01"
        )

        self.assertEqual(
            data["last_observation_date"],
            "2024-02-29",
        )

        self.assertEqual(
            data["end_date"], "2024-03-01"
        )


if __name__ == "__main__":
    unittest.main()
