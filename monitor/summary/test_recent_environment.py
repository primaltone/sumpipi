import sqlite3
import time
import unittest

from monitor.app.environment_quality import load_policy
from monitor.summary.environment_reader import (
    new_bucket,
    raw_segment,
)
from monitor.summary.recent_environment import (
    update_environment,
    environment_is_current,
    merge_recent_environment,
)


class RecentEnvironmentTests(unittest.TestCase):

    def setUp(self):
        self.db = sqlite3.connect(":memory:")
        self.db.row_factory = sqlite3.Row
        self.addCleanup(self.db.close)

        self.db.executescript("""
            CREATE TABLE water_samples (
                id INTEGER PRIMARY KEY,
                timestamp_utc INTEGER,
                time_quality TEXT
            );

            CREATE TABLE environment_samples (
                id INTEGER PRIMARY KEY,
                timestamp_utc INTEGER,
                time_quality TEXT,
                temperature_centi_f INTEGER,
                humidity_centi_pct INTEGER
            );
        """)

        self.policy = load_policy()

    def append(self, timestamp, temperature=6500,
               humidity=5000, quality="resolved"):
        self.db.execute("""
            INSERT INTO environment_samples
                (timestamp_utc, time_quality,
                 temperature_centi_f, humidity_centi_pct)
            VALUES (?, ?, ?, ?)
        """, (timestamp, quality, temperature, humidity))

        self.db.commit()

    def equivalent(self, start=0, end=90000):
        for quality in ("valid", "suspect", "all"):
            expected = new_bucket()
            actual = new_bucket()

            raw_segment(
                self.db, expected, start, end,
                quality, self.policy,
                time.monotonic() + 5,
            )

            merge_recent_environment(
                self.db, actual, start, end,
                quality, self.policy,
                time.monotonic() + 5, True,
            )

            self.assertEqual(actual, expected)

    def test_initial_build(self):
        self.append(5)
        self.append(60, 2000, 5000)
        self.append(3600, 6500, 0)
        self.append(86400, 6500, 11000)

        update_environment(self.db, self.policy)
        self.equivalent()

    def test_incremental_and_late(self):
        self.append(5)
        self.append(3600)
        update_environment(self.db, self.policy)

        self.append(10, 7000)

        self.assertFalse(
            environment_is_current(self.db, self.policy)
        )

        update_environment(self.db, self.policy)
        self.equivalent()

    def test_partial_intervals(self):
        for timestamp in (5, 10, 60, 65, 120, 125):
            self.append(timestamp)

        update_environment(self.db, self.policy)
        self.equivalent(7, 123)

    def test_idempotence(self):
        self.append(5)
        update_environment(self.db, self.policy)

        result = update_environment(self.db, self.policy)

        self.assertEqual(result["minutes"], 0)
        self.equivalent()

    def test_unresolved_time(self):
        self.append(5)
        self.append(None, quality="unresolved")

        update_environment(self.db, self.policy)
        self.equivalent()

    def test_rollback(self):
        self.append(5)
        update_environment(self.db, self.policy)

        self.db.execute("""
            CREATE TRIGGER reject_environment
            BEFORE UPDATE ON recent_environment_summary
            BEGIN
                SELECT RAISE(ABORT, 'Injected failure');
            END
        """)

        self.db.commit()
        self.append(10)

        with self.assertRaises(sqlite3.IntegrityError):
            update_environment(self.db, self.policy)

        self.assertFalse(
            environment_is_current(self.db, self.policy)
        )

        self.db.execute("DROP TRIGGER reject_environment")
        self.db.commit()

        update_environment(self.db, self.policy)
        self.equivalent()
