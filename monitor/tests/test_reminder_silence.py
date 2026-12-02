import tempfile
import threading
import unittest

from pathlib import Path
from unittest.mock import patch

from monitor.app import reminder_silence
from monitor.app.production_alarm import Monitor, deliver
from monitor.app.alarm_engine import AlarmState


class SilenceTests(unittest.TestCase):

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        self.path = Path(directory.name) / "alarms.db"

        self.monitor = Monitor(self.path)
        self.addCleanup(self.monitor.db.close)

        self.db = self.monitor.db
        self.monitor.alarm.state = AlarmState.HIGH
        self.monitor.height = 15
        self.monitor.save(("high_water",))

        self.incident_id = self.db.execute("""
            SELECT id FROM alarm_incidents
        """).fetchone()[0]

    def silence(self, minutes=15):
        with self.db:
            return reminder_silence.start(
                self.db, self.incident_id, minutes
            )

    def count(self):
        return self.db.execute("""
            SELECT COUNT(*) FROM alarm_suppressed_events
        """).fetchone()[0]

    def test_high_reminder_suppressed(self):
        self.silence()
        self.monitor.save(("reminder",))

        self.assertEqual(self.count(), 1)

        row = self.db.execute("""
            SELECT e.delivered_at, e.attempts
            FROM alarm_events e
            JOIN alarm_suppressed_events s
              ON s.event_id=e.id
        """).fetchone()

        self.assertIsNone(row["delivered_at"])
        self.assertEqual(row["attempts"], 0)

    def test_no_silence(self):
        self.monitor.save(("reminder",))
        self.assertEqual(self.count(), 0)

    def test_expiration(self):
        self.silence()

        with self.db:
            self.db.execute("""
                UPDATE alarm_incident_silences
                SET expires_at=0
            """)

        self.monitor.save(("reminder",))
        self.assertEqual(self.count(), 0)

    def test_manual_resume(self):
        self.silence()

        with self.db:
            reminder_silence.cancel(
                self.db, self.incident_id
            )

        self.monitor.save(("reminder",))
        self.assertEqual(self.count(), 0)

    def test_escalation(self):
        self.silence()

        self.monitor.alarm.state = AlarmState.CRITICAL
        self.monitor.height = 19
        self.monitor.save(("critical_water", "reminder"))

        self.assertEqual(self.count(), 0)

        count = self.db.execute("""
            SELECT COUNT(*) FROM alarm_incident_silences
        """).fetchone()[0]

        self.assertEqual(count, 0)

        with self.assertRaises(ValueError):
            self.silence()

    def test_recovery(self):
        self.silence()

        self.monitor.alarm.state = AlarmState.NORMAL
        self.monitor.save(("recovery",))

        self.assertEqual(self.count(), 0)

        count = self.db.execute("""
            SELECT COUNT(*) FROM alarm_incident_silences
        """).fetchone()[0]

        self.assertEqual(count, 0)

    def test_fault_reminders_not_suppressed(self):
        self.silence()

        self.monitor.quality.fault_active = True
        self.monitor.unavailable = True

        self.monitor.save((
            "sensor_fault",
            "sensor_fault_reminder",
            "monitoring_unavailable",
            "monitoring_reminder",
        ))

        self.assertEqual(self.count(), 0)

    def test_invalid_durations(self):
        for minutes in (0, 5, 120, True, "15", None):
            with self.assertRaises(ValueError):
                self.silence(minutes)

    def test_existing_queue_preserved(self):
        self.monitor.save(("reminder",))
        self.silence()
        self.monitor.save(("reminder",))

        self.assertEqual(self.count(), 1)

        pending = self.db.execute("""
            SELECT COUNT(*)
            FROM alarm_events e
            WHERE e.delivered_at IS NULL
              AND NOT EXISTS (
                  SELECT 1 FROM alarm_suppressed_events s
                  WHERE s.event_id=e.id
              )
        """).fetchone()[0]

        self.assertEqual(pending, 2)

    def test_delivery_worker_skips_suppressed(self):
        self.silence()
        self.monitor.save(("reminder",))

        stopping = threading.Event()
        messages = []

        def fake_notify(message, **kwargs):
            messages.append(message)
            stopping.set()

        with patch(
            "monitor.app.production_alarm.notify",
            side_effect=fake_notify,
        ):
            deliver(self.path, stopping)

        self.assertEqual(len(messages), 1)
        self.assertIn("High water confirmed", messages[0])

        row = self.db.execute("""
            SELECT delivered_at
            FROM alarm_events
            WHERE event='reminder'
        """).fetchone()

        self.assertIsNone(row["delivered_at"])

    def test_silence_persists_restart(self):
        self.silence()

        self.monitor.db.close()
        self.monitor = Monitor(self.path)
        self.addCleanup(self.monitor.db.close)
        self.db = self.monitor.db

        self.monitor.save(("reminder",))
        self.assertEqual(self.count(), 1)


if __name__ == "__main__":
    unittest.main()
