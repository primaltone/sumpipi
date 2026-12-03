import sqlite3
import time
import unittest

from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from monitor.db.recent_pump import encode_state
from monitor.db.reconstruction import CounterReconstructor
from monitor.queries.database import (
    QueryDatabaseError,
    QueryLimitError,
)
from monitor.queries.history_partition import ARCHIVE_END_EPOCH
from monitor.summary.recent_pump_reader import (
    merge_recent_activity,
    merge_recent_statistics,
)


class RecentPumpReaderTests(unittest.TestCase):

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        self.path = Path(directory.name) / "recent.db"
        self.db = sqlite3.connect(self.path)
        self.addCleanup(self.db.close)

        self.cutoff = ARCHIVE_END_EPOCH

        self.db.executescript("""
CREATE TABLE schema_version (
    version INTEGER PRIMARY KEY,
    applied_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
    description TEXT NOT NULL
) STRICT;
INSERT INTO schema_version VALUES (1, '2026-12-03 02:39:00', 'Initial raw historical data schema');
INSERT INTO schema_version VALUES (2, '2026-12-03 02:39:00', 'Historical pump activity and counter reconstruction');

            CREATE TABLE water_samples (
                id INTEGER PRIMARY KEY
            );

            CREATE TABLE recent_pump_checkpoint (
                id INTEGER PRIMARY KEY,
                last_sample_id INTEGER,
                state_json TEXT
            );

            CREATE TABLE recent_pump_activity (
                sample_id INTEGER PRIMARY KEY,
                completion_epoch INTEGER,
                time_quality TEXT,
                cycle_count INTEGER,
                runtime_ms INTEGER,
                status TEXT,
                flags_json TEXT
            );

            INSERT INTO water_samples VALUES (1), (2), (3);
        """)

        self.engine = CounterReconstructor()
        self.checkpoint()

        self.db.executemany("""
            INSERT INTO recent_pump_activity
            VALUES (?, ?, ?, ?, ?, ?, '[]')
        """, [
            (1, self.cutoff, "resolved",
             2, 14000, "accepted"),
            (2, self.cutoff + 10, "resolved",
             1, 8000, "accepted"),
            (3, self.cutoff + 20, "resolved",
             4, 28000, "provisional"),
        ])

        self.db.commit()

    def checkpoint(self, high=3):
        self.db.execute("""
            INSERT OR REPLACE INTO recent_pump_checkpoint
            VALUES (1, ?, ?)
        """, (high, encode_state(self.engine)))

        self.db.commit()

    def options(self, resolution="raw", limit=100):
        return SimpleNamespace(
            time_range=SimpleNamespace(
                start_epoch=self.cutoff - 60,
                end_epoch=self.cutoff + 60,
            ),
            resolution=resolution,
            bucket_seconds=60,
            max_points=limit,
        )

    def deadline(self):
        return time.monotonic() + 5

    def archive(self):
        return [{
            "activity_id": 1,
            "completion_epoch": self.cutoff - 5,
            "cycle_count": 1,
            "runtime_ms": 6000,
            "flags_json": "[]",
        }]

    def test_raw_boundary(self):
        points = merge_recent_activity(
            self.path, self.archive(),
            self.options(), self.deadline(),
        )

        self.assertEqual(len(points), 3)
        self.assertEqual(
            sum(p["cycle_count"] for p in points), 4
        )
        self.assertEqual(
            sum(p["runtime_ms"] for p in points), 28000
        )
        self.assertEqual(
            [p["source"] for p in points],
            ["archive", "recent", "recent"],
        )

    def test_aggregated_boundary(self):
        points = [
            dict(cycle_count=1, runtime_ms=6000,
                 activity_records=1),
            dict(cycle_count=0, runtime_ms=0,
                 activity_records=0),
        ]

        result = merge_recent_activity(
            self.path, points,
            self.options("1m"), self.deadline(),
        )

        self.assertEqual(result[0]["cycle_count"], 1)
        self.assertEqual(result[1]["cycle_count"], 3)
        self.assertEqual(result[1]["runtime_ms"], 22000)
        self.assertEqual(result[1]["activity_records"], 2)

    def test_statistics(self):
        totals = merge_recent_statistics(
            self.path,
            {"accepted": {
                "cycles": 10,
                "runtime_ms": 70000,
                "activity_records": 10,
            }},
            self.deadline(),
        )

        self.assertEqual(totals["accepted"]["cycles"], 13)
        self.assertEqual(
            totals["accepted"]["runtime_ms"], 92000
        )
        self.assertEqual(
            totals["provisional"]["cycles"], 4
        )

    def test_stale_checkpoint(self):
        self.checkpoint(high=2)

        with self.assertRaisesRegex(QueryDatabaseError, 'Recent pump reconstruction is incomplete'):
            merge_recent_statistics(
                self.path, {}, self.deadline()
            )

    def test_suspended_reconstruction(self):
        self.engine.suspended = True
        self.checkpoint()

        with self.assertRaisesRegex(QueryDatabaseError, 'Recent pump reconstruction is suspended'):
            merge_recent_statistics(
                self.path, {}, self.deadline()
            )

    def test_raw_limit(self):
        with self.assertRaises(QueryLimitError):
            merge_recent_activity(
                self.path, self.archive(),
                self.options(limit=2), self.deadline(),
            )

    def test_missing_checkpoint(self):
        self.db.execute(
            "DELETE FROM recent_pump_checkpoint"
        )
        self.db.commit()

        with self.assertRaisesRegex(QueryDatabaseError, 'Recent pump reconstruction is incomplete'):
            merge_recent_statistics(
                self.path, {}, self.deadline()
            )

    def test_half_open_end(self):
        options = self.options()
        options.time_range.end_epoch = self.cutoff + 10

        points = merge_recent_activity(
            self.path, [], options, self.deadline()
        )

        self.assertEqual(len(points), 1)
        self.assertEqual(
            points[0]["completion_epoch"], self.cutoff
        )
