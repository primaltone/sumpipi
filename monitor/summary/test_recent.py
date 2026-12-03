import sqlite3
import unittest

from monitor.summary.recent import (
    update_water,
    read_water,
    water_is_current,
)
from monitor.summary.water import WaterSummary


class RecentSummaryTests(unittest.TestCase):

    def setUp(self):
        self.db = sqlite3.connect(":memory:")

        self.db.execute("""
            CREATE TABLE water_samples (
                id INTEGER PRIMARY KEY,
                timestamp_utc INTEGER,
                time_quality TEXT,
                water_height_centi_in INTEGER
            )
        """)

        self.db.execute("""
            CREATE TABLE environment_samples (
                id INTEGER PRIMARY KEY,
                timestamp_utc INTEGER,
                time_quality TEXT
            )
        """)

    def tearDown(self):
        self.db.close()

    def append(self, timestamp, height, quality="resolved"):
        self.db.execute("""
            INSERT INTO water_samples
                (timestamp_utc, time_quality,
                 water_height_centi_in)
            VALUES (?, ?, ?)
        """, (timestamp, quality, height))

        self.db.commit()

    def expected(self):
        result = WaterSummary()

        for timestamp, height in self.db.execute("""
            SELECT timestamp_utc, water_height_centi_in
            FROM water_samples
            WHERE time_quality = 'resolved'
            ORDER BY timestamp_utc, id
        """):
            result.add(timestamp, height)

        return result

    def check_all_levels(self):
        for level in (60, 3600, 86400):
            self.assertEqual(
                read_water(self.db, level, 0, 172800),
                self.expected(),
            )

    def test_initial_build(self):
        for timestamp in (5, 10, 60, 3600, 86400):
            self.append(timestamp, 800)

        update_water(self.db)
        self.check_all_levels()
        self.assertTrue(water_is_current(self.db))

    def test_incremental_append(self):
        self.append(5, 800)
        update_water(self.db)

        self.append(10, 900)
        self.assertFalse(water_is_current(self.db))

        result = update_water(self.db)

        self.assertEqual(result["minutes"], 1)
        self.check_all_levels()

    def test_late_observation(self):
        self.append(5, 800)
        self.append(3600, 1000)
        update_water(self.db)

        self.append(10, 900)
        update_water(self.db)

        self.check_all_levels()

    def test_idempotent(self):
        self.append(5, 800)
        update_water(self.db)

        result = update_water(self.db)

        self.assertEqual(result["minutes"], 0)
        self.check_all_levels()

    def test_unresolved_time(self):
        self.append(5, 800)
        self.append(None, 900, "unresolved")

        update_water(self.db)

        self.check_all_levels()
        self.assertTrue(water_is_current(self.db))

    def test_quality_and_duplicate_time(self):
        self.append(5, 800)
        self.append(5, 4000)
        self.append(60, 900)

        update_water(self.db)
        self.check_all_levels()

    def test_midnight_boundary(self):
        self.append(86399, 800)
        update_water(self.db)

        self.append(86400, 900)
        update_water(self.db)

        self.check_all_levels()

    def test_transaction_rollback(self):
        self.append(5, 800)
        update_water(self.db)

        self.db.execute("""
            CREATE TRIGGER reject_summary
            BEFORE UPDATE ON recent_water_summary
            BEGIN
                SELECT RAISE(ABORT, 'Injected failure');
            END
        """)

        self.db.commit()
        self.append(10, 900)

        with self.assertRaises(sqlite3.IntegrityError):
            update_water(self.db)

        self.assertFalse(water_is_current(self.db))

        self.db.execute("DROP TRIGGER reject_summary")
        self.db.commit()

        update_water(self.db)
        self.check_all_levels()


if __name__ == "__main__":
    unittest.main()
