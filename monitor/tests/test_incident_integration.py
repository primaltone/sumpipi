import json
import tempfile
import unittest

from pathlib import Path

from flask import Flask

from monitor.app.production_alarm import Monitor
from monitor.app.alarm_engine import AlarmState
from monitor.api.routes.alarms import blueprint
from monitor.app import incidents


class IntegrationTests(unittest.TestCase):

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)

        self.path = (
            Path(self.directory.name) / "alarms.db"
        )

        self.monitor = Monitor(self.path)
        self.addCleanup(self.close)

        app = Flask(__name__)
        app.config["ALARM_DATABASE"] = self.path
        app.register_blueprint(blueprint)

        self.client = app.test_client()

    def close(self):
        self.monitor.db.close()

    def active(self):
        return incidents.active_incidents(
            self.monitor.db
        )

    def activate(self):
        self.monitor.alarm.state = AlarmState.HIGH
        self.monitor.height = 15
        self.monitor.incident_peak = 15
        self.monitor.save(("high_water",))

    def test_monitor_activation_and_event_link(self):
        self.activate()

        row = self.active()[0]

        self.assertEqual(row["category"], "water")
        self.assertEqual(row["peak_water_height_in"], 15)

        event = self.monitor.db.execute("""
            SELECT e.event, l.incident_id
            FROM alarm_events e
            JOIN alarm_incident_events l
              ON l.event_id=e.id
        """).fetchone()

        self.assertEqual(event["event"], "high_water")
        self.assertEqual(event["incident_id"], row["id"])

    def test_peak_between_heartbeats(self):
        self.activate()

        self.monitor.incident_peak = 17.5
        self.monitor.height = 15
        self.monitor.save()

        self.assertEqual(
            self.active()[0]["peak_water_height_in"],
            17.5
        )

    def test_peak_preserved_on_recovery(self):
        self.activate()

        self.monitor.incident_peak = 17.5
        self.monitor.alarm.state = AlarmState.NORMAL
        self.monitor.height = 10
        self.monitor.save(("recovery",))

        row = self.monitor.db.execute("""
            SELECT * FROM alarm_incidents
        """).fetchone()

        self.assertIsNotNone(row["recovered_at"])
        self.assertEqual(row["peak_water_height_in"], 17.5)

        self.assertEqual(len(self.active()), 0)

    def test_restart_preserves_incident(self):
        self.activate()
        incident_id = self.active()[0]["id"]

        self.monitor.db.close()
        self.monitor = Monitor(self.path)
        self.monitor.save()

        self.assertEqual(len(self.active()), 1)
        self.assertEqual(self.active()[0]["id"], incident_id)
        self.assertEqual(
            self.monitor.alarm.state,
            AlarmState.HIGH
        )

    def test_atomic_failure(self):
        self.monitor.db.execute("""
            CREATE TRIGGER reject_test_event
            BEFORE INSERT ON alarm_events
            BEGIN
                SELECT RAISE(ABORT, 'test failure');
            END
        """)
        self.monitor.db.commit()

        import sqlite3

        with self.assertRaises(sqlite3.IntegrityError):
            self.activate()

        self.assertEqual(len(self.active()), 0)

        count = self.monitor.db.execute("""
            SELECT COUNT(*) FROM alarm_events
        """).fetchone()[0]

        self.assertEqual(count, 0)

    def test_api_empty(self):
        result = self.client.get(
            "/api/v1/alarms/incidents"
        ).get_json()

        self.assertEqual(result["status"], "ok")
        self.assertEqual(result["counts"]["total"], 0)

    def test_api_active(self):
        self.activate()

        result = self.client.get(
            "/api/v1/alarms/incidents"
        ).get_json()

        self.assertEqual(result["counts"]["active"], 1)
        self.assertEqual(
            result["counts"]["unacknowledged"], 1
        )
        self.assertEqual(
            result["incidents"][0]["event_count"], 1
        )

        self.assertNotIn(
            "acknowledged_by", result["incidents"][0]
        )

    def test_api_invalid_limit(self):
        for value in ("0", "1001", "invalid"):
            response = self.client.get(
                "/api/v1/alarms/incidents?limit=" + value
            )
            self.assertEqual(response.status_code, 400)

    def test_api_read_only(self):
        response = self.client.post(
            "/api/v1/alarms/incidents",
            json={"action": "acknowledge"},
        )

        self.assertEqual(response.status_code, 405)

    def test_api_before_migration(self):
        with self.monitor.db:
            self.monitor.db.execute(
                "DROP TABLE alarm_incident_events"
            )
            self.monitor.db.execute(
                "DROP TABLE alarm_incident_notes"
            )
            self.monitor.db.execute(
                "DROP TABLE alarm_incidents"
            )

        result = self.client.get(
            "/api/v1/alarms/incidents"
        ).get_json()

        self.assertEqual(
            result["status"], "not_initialized"
        )

    def test_configurable_plausibility(self):
        self.assertTrue(
            incidents.plausible_height(33, 35)
        )
        self.assertFalse(
            incidents.plausible_height(31, 30)
        )


if __name__ == "__main__":
    unittest.main()
