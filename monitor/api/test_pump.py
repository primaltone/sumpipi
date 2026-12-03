"""Pump activity and statistics API regression tests."""

import sqlite3
import unittest

from contextlib import closing, contextmanager
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from monitor.api.app import create_app


class PumpAPITests(unittest.TestCase):

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        self.path = Path(directory.name) / "pump.db"

        with closing(sqlite3.connect(self.path)) as db:
            db.executescript("""
                CREATE TABLE reconstruction_runs (
                    id INTEGER PRIMARY KEY,
                    status TEXT,
                    algorithm_version TEXT,
                    completed_at TEXT
                );

                CREATE TABLE water_samples (
                    id INTEGER PRIMARY KEY,
                    timestamp_utc INTEGER,
                    time_quality TEXT
                );

                CREATE TABLE pump_activity (
                    id INTEGER PRIMARY KEY,
                    run_id INTEGER,
                    current_sample_id INTEGER,
                    cycle_count INTEGER,
                    runtime_ms INTEGER,
                    status TEXT,
                    flags_json TEXT
                );

                CREATE INDEX idx_water_utc_time
                    ON water_samples(timestamp_utc);
                CREATE INDEX idx_activity_sample_run_status
                    ON pump_activity(
                        current_sample_id, run_id, status
                    );

                INSERT INTO reconstruction_runs VALUES
                    (1, 'complete', 'test', '2026-01-01'),
                    (2, 'partial', 'test', '2026-01-02'),
                    (3, 'running', 'test', NULL);

                INSERT INTO water_samples VALUES
                    (1, 100, 'resolved'),
                    (2, 100, 'resolved'),
                    (3, 110, 'resolved'),
                    (4, 120, 'resolved'),
                    (5, 130, 'resolved'),
                    (6, 140, 'resolved'),
                    (7, NULL, 'ambiguous'),
                    (8, 100, 'resolved');

                INSERT INTO pump_activity VALUES
                    (1, 1, 1, 999, 999999, 'accepted', '[]'),
                    (2, 2, 2, 1, 6000, 'accepted', '[]'),
                    (3, 2, 3, 2, 14000, 'accepted', '[]'),
                    (4, 2, 4, 4, 28000, 'provisional', '[]'),
                    (5, 2, 5, 5, 35000, 'excluded', '[]'),
                    (6, 2, 6, 1, 8000, 'accepted', '[]'),
                    (7, 2, 7, 1, 7000, 'accepted', '[]'),
                    (8, 3, 8, 888, 888888, 'accepted', '[]');
            """)

        @contextmanager
        def connection(database, timeout_seconds=5):
            uri = self.path.as_uri() + "?mode=ro"

            with closing(sqlite3.connect(
                uri, uri=True
            )) as db:
                db.row_factory = sqlite3.Row
                db.execute("PRAGMA query_only=ON")
                yield db

        patcher = patch(
            "monitor.api.routes.history.query_connection",
            connection,
        )

        patcher.start()
        self.addCleanup(patcher.stop)

        self.client = create_app({
            "TESTING": True,
            "HISTORICAL_DATABASE": self.path,
            "PUMP_NOMINAL_GPM": 34.0,
        }).test_client()

    def activity(self, resolution="raw", **kwargs):
        parameters = {
            "start": "1970-01-01T00:01:40Z",
            "end": "1970-01-01T00:02:20Z",
            "resolution": resolution,
        }

        parameters.update(kwargs)

        response = self.client.get(
            "/api/v1/pump/activity",
            query_string=parameters,
        )

        self.assertEqual(response.status_code, 200)

        return response.json

    def statistics(self):
        response = self.client.get(
            "/api/v1/pump/statistics"
        )

        self.assertEqual(response.status_code, 200)

        return response.json

    def test_raw_activity(self):
        result = self.activity()

        self.assertEqual(result["reconstruction_run_id"], 2)
        self.assertEqual(result["status"], "partial")
        self.assertEqual(result["point_count"], 2)
        self.assertNotIn("range_coverage", result)

        self.assertEqual(
            sum(p["cycle_count"] for p in result["points"]),
            3,
        )

        self.assertEqual(
            sum(p["runtime_ms"] for p in result["points"]),
            20000,
        )

    def test_aggregated_activity(self):
        result = self.activity("1m")

        self.assertEqual(result["point_count"], 2)

        first, second = result["points"]

        self.assertEqual(first["cycle_count"], 3)
        self.assertEqual(first["runtime_ms"], 20000)
        self.assertEqual(first["activity_records"], 2)

        self.assertEqual(second["cycle_count"], 0)
        self.assertEqual(second["coverage_status"], "unknown")

    def test_coverage_preserves_activity(self):
        from monitor.api.routes.history import (
            classify_pump_coverage,
        )

        app = create_app({
            "TESTING": True,
            "HISTORICAL_DATABASE": self.path,
            "PUMP_COVERAGE_DATABASE": self.path,
        })

        points = [
            {
                "start_epoch": 100,
                "end_epoch": 110,
                "cycle_count": 0,
                "runtime_ms": 0,
            },
            {
                "start_epoch": 110,
                "end_epoch": 120,
                "cycle_count": 3,
                "runtime_ms": 20000,
            },
            {
                "start_epoch": 120,
                "end_epoch": 130,
                "cycle_count": 0,
                "runtime_ms": 0,
            },
        ]

        with app.app_context(), patch(
            "monitor.api.routes.history.historical_coverage",
            return_value=[(100, 115)],
        ):
            classify_pump_coverage(
                points, 100, 130, {"status": "complete"}
            )

        self.assertEqual(
            [p["coverage_status"] for p in points],
            ["complete", "partial", "unknown"],
        )
        self.assertEqual(
            [p["covered_seconds"] for p in points],
            [10, 5, 0],
        )
        self.assertEqual(points[1]["cycle_count"], 3)
        self.assertEqual(points[1]["runtime_ms"], 20000)

        with app.app_context(), patch(
            "monitor.api.routes.history.historical_coverage",
            side_effect=RuntimeError("Stale coverage"),
        ):
            classify_pump_coverage(
                points, 100, 130, {"status": "complete"}
            )

        self.assertTrue(all(
            p["coverage_status"] == "unknown"
            for p in points
        ))
        self.assertEqual(points[1]["cycle_count"], 3)

    def test_recent_coverage_failure_preserves_archive(self):
        from monitor.api.routes.history import (
            classify_pump_coverage,
            ARCHIVE_END_EPOCH,
        )

        cutoff = ARCHIVE_END_EPOCH

        app = create_app({
            "TESTING": True,
            "HISTORICAL_DATABASE": self.path,
            "PUMP_COVERAGE_DATABASE": self.path,
            "RECENT_DATABASE": self.path,
        })

        points = [
            {
                "start_epoch": cutoff - 20,
                "end_epoch": cutoff - 10,
                "cycle_count": 0,
            },
            {
                "start_epoch": cutoff,
                "end_epoch": cutoff + 10,
                "cycle_count": 2,
            },
        ]

        with app.app_context(), patch(
            "monitor.api.routes.history.historical_coverage",
            return_value=[(cutoff - 30, cutoff - 1)],
        ), patch(
            "monitor.api.routes.history.recent_coverage",
            side_effect=RuntimeError("Stale checkpoint"),
        ):
            classify_pump_coverage(
                points, cutoff - 20, cutoff + 10,
                {"status": "complete"},
            )

        self.assertEqual(
            points[0]["coverage_status"], "complete"
        )
        self.assertEqual(
            points[1]["coverage_status"], "unknown"
        )
        self.assertEqual(points[1]["cycle_count"], 2)


    def test_estimated_volume(self):
        result = self.activity()

        gallons = sum(
            p["estimated_gallons"]
            for p in result["points"]
        )

        self.assertAlmostEqual(gallons, 34 / 3)

    def test_lifetime_statistics(self):
        result = self.statistics()
        stats = result["statistics"]

        self.assertEqual(result["reconstruction_run_id"], 2)
        self.assertEqual(stats["lifetime_cycles"], "5")
        self.assertEqual(stats["lifetime_runtime_ms"], "35000")
        self.assertEqual(stats["average_cycle_seconds"], 7)
        self.assertEqual(stats["activity_records"], 4)

        self.assertAlmostEqual(
            stats["estimated_gallons"],
            35000 * 34 / 60000,
        )

    def test_provisional_separation(self):
        result = self.statistics()

        self.assertEqual(
            result["provisional"]["cycles"], "4"
        )

        self.assertEqual(
            result["provisional"]["runtime_ms"], "28000"
        )

    def test_unknown_coverage(self):
        result = self.statistics()

        self.assertEqual(
            result["coverage_status"], "not_evaluated"
        )

    def test_unavailable_reconstruction(self):
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("DELETE FROM reconstruction_runs")

        result = self.statistics()

        self.assertEqual(result["status"], "unavailable")
        self.assertIsNone(result["statistics"])

        result = self.activity()

        self.assertEqual(result["status"], "unavailable")
        self.assertEqual(result["points"], [])

    def test_zero_accepted_activity(self):
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("""
                DELETE FROM pump_activity
                WHERE status = 'accepted'
            """)

        result = self.statistics()
        stats = result["statistics"]

        self.assertEqual(stats["lifetime_cycles"], "0")
        self.assertIsNone(stats["average_cycle_seconds"])

    def test_unexpected_parameter(self):
        response = self.client.get(
            "/api/v1/pump/statistics?run_id=1"
        )

        self.assertEqual(response.status_code, 400)


if __name__ == "__main__":
    unittest.main()
