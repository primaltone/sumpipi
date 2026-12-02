import tempfile
import unittest

from pathlib import Path

from flask import Flask

from monitor.app.production_alarm import Monitor
from monitor.app.alarm_engine import AlarmState
from monitor.app import reminder_silence
from monitor.api.routes.alarms import blueprint


class NotificationReportingTests(unittest.TestCase):

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        path = Path(directory.name) / "alarms.db"

        self.monitor = Monitor(path)
        self.addCleanup(self.monitor.db.close)

        self.db = self.monitor.db

        self.monitor.alarm.state = AlarmState.HIGH
        self.monitor.height = 15
        self.monitor.status = "ok"
        self.monitor.save(("high_water",))

        self.incident_id = self.db.execute("""
            SELECT id FROM alarm_incidents
        """).fetchone()[0]

        app = Flask(__name__)
        app.config.update(
            TESTING=True,
            ALARM_DATABASE=path,
        )

        app.register_blueprint(blueprint)
        self.client = app.test_client()

    def get(self, endpoint):
        response = self.client.get(
            f"/api/v1/alarms/{endpoint}"
        )

        self.assertEqual(response.status_code, 200)
        return response.get_json()

    def suppress(self):
        with self.db:
            reminder_silence.start(
                self.db, self.incident_id, 15
            )

        self.monitor.save(("reminder",))

    def test_suppressed_not_pending(self):
        self.suppress()

        status = self.get("status")

        self.assertEqual(
            status["pending_notifications"], 1
        )

    def test_three_delivery_states(self):
        self.monitor.save(("reminder",))
        self.suppress()

        with self.db:
            self.db.execute("""
                UPDATE alarm_events
                SET delivered_at=timestamp
                WHERE event='high_water'
            """)

        result = self.get("events")

        self.assertEqual(
            [row["delivery_status"]
             for row in result["events"]],
            ["suppressed", "pending", "delivered"]
        )

        suppressed = result["events"][0]

        self.assertIsNone(suppressed["delivered_at"])
        self.assertIsNotNone(suppressed["suppressed_at"])

        self.assertEqual(
            self.get("status")["pending_notifications"], 1
        )

    def test_legacy_database(self):
        with self.db:
            self.db.execute(
                "DROP TABLE alarm_suppressed_events"
            )

        result = self.get("events")

        self.assertEqual(result["status"], "ok")
        self.assertEqual(
            result["events"][0]["delivery_status"],
            "pending"
        )

        self.assertIsNone(
            result["events"][0]["suppressed_at"]
        )

        self.assertEqual(
            self.get("status")["pending_notifications"], 1
        )

    def test_suppressed_history(self):
        self.suppress()

        result = self.get("suppressed-events")

        self.assertEqual(result["status"], "ok")
        self.assertEqual(len(result["events"]), 1)

        self.assertEqual(
            result["events"][0]["reason"],
            "owner_reminder_silence"
        )


if __name__ == "__main__":
    unittest.main()
