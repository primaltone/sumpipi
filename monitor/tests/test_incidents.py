import sqlite3
import tempfile
import unittest

from pathlib import Path

from monitor.app import incidents


T1 = "2026-12-02T12:00:00+00:00"
T2 = "2026-12-02T12:01:00+00:00"
T3 = "2026-12-02T12:02:00+00:00"


class IncidentTests(unittest.TestCase):

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)

        self.path = Path(self.directory.name) / "alarms.db"
        self.db = self.connect()
        self.addCleanup(self.close)

        self.db.execute("""
            CREATE TABLE alarm_events (
                id INTEGER PRIMARY KEY,
                event TEXT NOT NULL
            )
        """)

        incidents.initialize(self.db)
        self.db.commit()

    def connect(self):
        db = sqlite3.connect(self.path)
        db.row_factory = sqlite3.Row
        db.execute("PRAGMA foreign_keys=ON")
        return db

    def close(self):
        self.db.close()

    def sync(
        self, water="normal", sensor=False,
        monitoring=False, peak=None,
        now=T1, events=()
    ):
        with self.db:
            return incidents.synchronize(
                self.db,
                {
                    "water_alarm": water,
                    "sensor_fault": sensor,
                    "monitoring_unavailable": monitoring,
                },
                now,
                events,
                peak,
            )

    def active(self):
        return incidents.active_incidents(self.db)

    def test_normal(self):
        self.sync()
        self.assertEqual(len(self.active()), 0)

    def test_activation(self):
        self.sync(
            water="high", peak=14.5,
            events=("high_water",)
        )

        row = self.active()[0]
        self.assertEqual(row["category"], "water")
        self.assertEqual(row["origin"], "detected")
        self.assertEqual(row["started_at"], T1)
        self.assertEqual(row["peak_water_height_in"], 14.5)

    def test_escalation(self):
        self.sync(water="high", peak=15)
        incident_id = self.active()[0]["id"]

        with self.db:
            incidents.acknowledge(
                self.db, incident_id, "owner", T1
            )

        self.sync(
            water="critical", peak=19, now=T2
        )

        row = self.active()[0]

        self.assertEqual(row["id"], incident_id)
        self.assertEqual(row["started_at"], T1)
        self.assertEqual(row["highest_severity"], "critical")
        self.assertEqual(row["peak_water_height_in"], 19)
        self.assertIsNone(row["acknowledged_at"])

    def test_recovery_and_recurrence(self):
        self.sync(water="high")
        original = self.active()[0]["id"]

        mapping = self.sync(now=T2)

        self.assertEqual(mapping["water"], original)
        self.assertEqual(len(self.active()), 0)

        row = self.db.execute("""
            SELECT * FROM alarm_incidents WHERE id=?
        """, (original,)).fetchone()

        self.assertEqual(row["recovered_at"], T2)

        self.sync(water="high", now=T3)
        self.assertNotEqual(self.active()[0]["id"], original)

    def test_concurrent_incidents(self):
        self.sync(
            water="critical",
            sensor=True,
            monitoring=True
        )

        self.assertEqual(len(self.active()), 3)

        self.sync(
            water="critical",
            sensor=False,
            monitoring=True,
            now=T2
        )

        self.assertEqual(len(self.active()), 2)

    def test_peak_filter(self):
        self.sync(water="high", peak=15)

        for peak in (-1, 32, 100, float("nan"), 14):
            self.sync(water="high", peak=peak, now=T2)

        self.assertEqual(
            self.active()[0]["peak_water_height_in"], 15
        )

        self.sync(water="high", peak=16, now=T3)

        self.assertEqual(
            self.active()[0]["peak_water_height_in"], 16
        )

    def test_restart(self):
        self.sync(water="high", peak=15)
        original = self.active()[0]["id"]

        self.db.close()
        self.db = self.connect()

        incidents.initialize(self.db)

        self.sync(water="high", peak=16, now=T2)

        self.assertEqual(len(self.active()), 1)
        self.assertEqual(self.active()[0]["id"], original)
        self.assertEqual(self.active()[0]["started_at"], T1)

    def test_acknowledgment(self):
        self.sync(water="high")
        incident_id = self.active()[0]["id"]

        with self.db:
            self.assertTrue(incidents.acknowledge(
                self.db, incident_id, "owner", T1
            ))
            self.assertFalse(incidents.acknowledge(
                self.db, incident_id, "owner", T2
            ))

        self.assertEqual(len(self.active()), 1)
        self.assertEqual(
            self.active()[0]["acknowledged_at"], T1
        )

        self.sync(now=T3)

        with self.db:
            self.assertFalse(incidents.acknowledge(
                self.db, incident_id, "owner", T3
            ))

    def test_notes(self):
        self.sync(water="high")
        incident_id = self.active()[0]["id"]

        with self.db:
            incidents.add_note(
                self.db, incident_id,
                "owner", "Checked float switch.", T2
            )

        row = self.db.execute("""
            SELECT * FROM alarm_incident_notes
        """).fetchone()

        self.assertEqual(row["incident_id"], incident_id)
        self.assertEqual(row["note"], "Checked float switch.")

        with self.assertRaises(ValueError):
            incidents.add_note(
                self.db, incident_id, "owner", ""
            )

        with self.assertRaises(ValueError):
            incidents.add_note(
                self.db, 9999, "owner", "Invalid incident"
            )

    def test_event_association(self):
        mapping = self.sync(
            water="high",
            events=("high_water",)
        )

        with self.db:
            cursor = self.db.execute("""
                INSERT INTO alarm_events(event)
                VALUES ('high_water')
            """)

            incidents.link_event(
                self.db, cursor.lastrowid,
                "high_water", mapping
            )

        row = self.db.execute("""
            SELECT * FROM alarm_incident_events
        """).fetchone()

        self.assertEqual(row["incident_id"], mapping["water"])

    def test_atomic_rollback(self):
        with self.assertRaises(RuntimeError):
            with self.db:
                incidents.synchronize(
                    self.db,
                    {
                        "water_alarm": "high",
                        "sensor_fault": False,
                        "monitoring_unavailable": False,
                    },
                    T1
                )
                raise RuntimeError("Simulated failure")

        self.assertEqual(len(self.active()), 0)

    def test_restored_incident(self):
        self.sync(water="critical")

        self.assertEqual(
            self.active()[0]["origin"], "restored"
        )

    def test_migration_preserves_events(self):
        with self.db:
            self.db.execute("""
                INSERT INTO alarm_events(event)
                VALUES ('test_notification')
            """)

            incidents.initialize(self.db)
            incidents.initialize(self.db)

        count = self.db.execute("""
            SELECT COUNT(*) FROM alarm_events
        """).fetchone()[0]

        self.assertEqual(count, 1)


if __name__ == "__main__":
    unittest.main()
