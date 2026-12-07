import json
import secrets
import tempfile
import unittest

from datetime import datetime
from pathlib import Path

from flask import Flask
from werkzeug.security import generate_password_hash

from monitor.api import security, owner_operations
from monitor.api.routes import alarms
from monitor.app.production_alarm import Monitor
from monitor.app.alarm_engine import AlarmState
from monitor.app import status_schedule


ORIGIN = "https://sumppi.example.test"
PASSWORD = "temporary-test-password"


class OwnerOperationTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.password_hash = generate_password_hash(
            PASSWORD, method="scrypt"
        )

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        root = Path(directory.name)

        config = root / "auth.json"
        config.write_text(json.dumps({
            "password_hash": self.password_hash,
            "secret_key": secrets.token_hex(32),
            "origin": ORIGIN,
            "public_owner": {"origin": "https://public.example.test"},
        }))
        config.chmod(0o600)

        self.monitor = Monitor(root / "alarms.db")
        self.addCleanup(self.monitor.db.close)

        self.monitor.alarm.state = AlarmState.HIGH
        self.monitor.height = 15
        self.monitor.incident_peak = 15
        self.monitor.save(("high_water",))

        self.incident_id = self.monitor.db.execute("""
            SELECT id FROM alarm_incidents
        """).fetchone()[0]

        self.app = Flask(__name__)
        self.app.config.update(
            TESTING=True,
            ALARM_DATABASE=root / "alarms.db",
        )

        security.install(
            self.app, config, root / "auth.db"
        )

        self.app.register_blueprint(
            owner_operations.blueprint
        )

        self.app.register_blueprint(alarms.blueprint)
        self.client = self.app.test_client()
        self.csrf = None

    def login(self):
        response = self.client.post(
            "/api/v1/auth/login",
            base_url=ORIGIN,
            headers={"Origin": ORIGIN},
            json={"password": PASSWORD},
        )

        self.assertEqual(response.status_code, 200)
        self.csrf = response.get_json()["csrf_token"]

    def post(self, action, payload=None, csrf=True,
             incident_id=None):

        headers = {"Origin": ORIGIN}

        if csrf and self.csrf:
            headers["X-CSRF-Token"] = self.csrf

        incident_id = (
            self.incident_id
            if incident_id is None
            else incident_id
        )

        return self.client.post(
            f"/api/v1/owner/incidents/{incident_id}/{action}",
            base_url=ORIGIN,
            headers=headers,
            json=payload,
        )

    def audit_count(self):
        return self.monitor.db.execute("""
            SELECT COUNT(*) FROM alarm_incident_actions
        """).fetchone()[0]

    def test_guest_rejected(self):
        self.assertEqual(
            self.post("acknowledge").status_code, 401
        )
        self.assertEqual(self.audit_count(), 0)

    def test_csrf_required(self):
        self.login()

        self.assertEqual(
            self.post("acknowledge", csrf=False).status_code,
            403
        )
        self.assertEqual(self.audit_count(), 0)

    def test_acknowledgment(self):
        self.login()

        result = self.post("acknowledge")

        self.assertEqual(result.status_code, 200)
        self.assertTrue(result.get_json()["changed"])
        self.assertEqual(self.audit_count(), 1)

        self.assertEqual(
            self.monitor.alarm.state, AlarmState.HIGH
        )

        result = self.post("acknowledge")

        self.assertFalse(result.get_json()["changed"])
        self.assertEqual(self.audit_count(), 1)

    def test_recovered_incident(self):
        self.login()

        self.monitor.alarm.state = AlarmState.NORMAL
        self.monitor.save(("recovery",))

        self.assertEqual(
            self.post("acknowledge").status_code, 409
        )

    def test_missing_incident(self):
        self.login()

        self.assertEqual(
            self.post(
                "acknowledge", incident_id=9999
            ).status_code,
            404
        )

    def test_add_note(self):
        self.login()

        response = self.post(
            "notes", {"note": "Checked float switch."}
        )

        self.assertEqual(response.status_code, 201)
        self.assertEqual(self.audit_count(), 1)

        row = self.monitor.db.execute("""
            SELECT note FROM alarm_incident_notes
        """).fetchone()

        self.assertEqual(row["note"], "Checked float switch.")

    def test_invalid_notes(self):
        self.login()

        for note in ("", " ", "x" * 2001, None, 123):
            self.assertEqual(
                self.post(
                    "notes", {"note": note}
                ).status_code,
                400
            )

        self.assertEqual(self.audit_count(), 0)

    def test_notes_private(self):
        path = (
            f"/api/v1/owner/incidents/"
            f"{self.incident_id}/notes"
        )

        response = self.client.get(
            path, base_url=ORIGIN
        )

        self.assertEqual(response.status_code, 401)

        self.login()

        self.post("notes", {"note": "Private note"})

        response = self.client.get(
            path, base_url=ORIGIN
        )

        self.assertEqual(response.status_code, 200)
        self.assertEqual(
            response.get_json()["notes"][0]["note"],
            "Private note"
        )

    def test_revoked_cookie_rejected(self):
        self.login()

        cookie = self.client.get_cookie(
            "sumppi_owner",
            domain="sumppi.example.test",
            path="/api/v1/",
        )

        self.assertIsNotNone(cookie)

        response = self.client.post(
            "/api/v1/auth/logout",
            base_url=ORIGIN,
            headers={
                "Origin": ORIGIN,
                "X-CSRF-Token": self.csrf,
            },
        )

        self.assertEqual(response.status_code, 200)

        self.client.set_cookie(
            "sumppi_owner",
            cookie.value,
            domain="sumppi.example.test",
            path="/api/v1/",
        )

        self.assertEqual(
            self.post("acknowledge").status_code, 401
        )

    def test_silencing_permission(self):
        self.login()

        response = self.client.get(
            "/api/v1/auth/status",
            base_url=ORIGIN,
        )

        permissions = response.get_json()["permissions"]

        self.assertTrue(
            permissions["acknowledge_incidents"]
        )
        self.assertTrue(
            permissions["add_incident_notes"]
        )
        self.assertTrue(
            permissions["silence_reminders"]
        )


    def test_guest_cannot_silence(self):
        response = self.post(
            "silence", {"minutes": 15}
        )
        self.assertEqual(response.status_code, 401)

    def test_owner_can_silence_and_resume(self):
        self.login()

        response = self.post(
            "silence", {"minutes": 30}
        )
        self.assertEqual(response.status_code, 200)

        response = self.post("resume")
        self.assertEqual(response.status_code, 200)
        self.assertTrue(response.get_json()["changed"])

        self.assertEqual(self.audit_count(), 2)

    def test_silence_requires_csrf(self):
        self.login()

        response = self.post(
            "silence", {"minutes": 15}, csrf=False
        )

        self.assertEqual(response.status_code, 403)

    def test_critical_cannot_be_silenced(self):
        self.login()

        self.monitor.alarm.state = AlarmState.CRITICAL
        self.monitor.save(("critical_water",))

        response = self.post(
            "silence", {"minutes": 15}
        )

        self.assertEqual(response.status_code, 400)


    def test_status_schedule_is_private_and_requires_csrf(self):
        url = "/api/v1/owner/status-report"
        self.assertEqual(self.client.get(url, base_url=ORIGIN).status_code, 401)
        self.login()
        self.assertEqual(self.client.get(url, base_url=ORIGIN).status_code, 200)
        self.assertEqual(self.client.put(url, base_url=ORIGIN,
            headers={"Origin": ORIGIN}, json={}).status_code, 403)

    def test_status_schedule_validated_versioned_and_audited(self):
        self.login()
        url = "/api/v1/owner/status-report"
        headers = {"Origin": ORIGIN, "X-CSRF-Token": self.csrf}
        original = self.client.get(url, base_url=ORIGIN).get_json()
        self.assertEqual(original["revision"], 0)
        self.assertFalse(original["delivery_enabled"])
        settings = {**original["settings"], "cadence": "monthly", "month_day": 31}
        def save(revision, values):
            return self.client.put(url, base_url=ORIGIN, headers=headers,
                json={"revision": revision, "settings": values})

        self.assertEqual(save(0, {**settings, "time": "24:00"}).status_code, 400)
        self.assertEqual(save(0, {**settings, "weekday": True}).status_code, 400)
        response = save(0, settings)
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.get_json()["revision"], 1)
        self.assertFalse(response.get_json()["delivery_enabled"])
        self.assertEqual(save(0, settings).status_code, 409)
        self.assertEqual(save(1, settings).get_json()["revision"], 1)
        self.assertEqual(self.client.get(url, base_url=ORIGIN).get_json()["settings"], settings)
        audit = self.monitor.db.execute(
            "SELECT revision, actor FROM status_report_settings_history"
        ).fetchall()
        self.assertEqual([tuple(row) for row in audit], [(1, "owner")])
        notices = self.monitor.db.execute(
            "SELECT message FROM owner_activity_notices"
        ).fetchall()
        self.assertEqual(len(notices), 1)
        self.assertIn("Before: weekly", notices[0][0])
        self.assertIn("After: monthly on day 31", notices[0][0])


    def test_public_alarm_configuration_and_owner_only_atomic_update(self):
        public = "https://public.example.test"
        proxy = {security.PUBLIC_TRANSPORT_HEADER: "public", "Origin": public}
        url = "/api/v1/alarms/configuration"
        owner_url = "/api/v1/owner/alarm-settings"
        original = self.client.get(url, base_url=public, headers=proxy).get_json()
        self.assertEqual(set(original), {
            "schema_version", "alarm_revision", "alarms", "report_revision", "report",
        })
        self.assertEqual(original["alarms"]["water_offline_delay_seconds"], 30)
        self.assertEqual(original["alarms"]["water_offline_reminder_seconds"], 300)
        self.assertEqual(original["alarms"]["water_offline_recovery_seconds"], 10)
        self.assertIsNone(original["alarms"]["water_offline_reminder_limit"])
        self.assertTrue(original["alarms"]["water_offline_enabled"])
        self.assertTrue(original["alarms"]["water_fault_enabled"])
        self.assertEqual(original["alarms"]["high_water_in"], 12.5)
        self.assertEqual(original["alarms"]["critical_water_in"], 16.0)
        self.assertTrue(original["alarms"]["offline_enabled"])
        payload = {key: original[key] for key in (
            "alarm_revision", "alarms", "report_revision", "report",
        )}
        payload["alarms"]["high_enabled"] = False
        payload["alarms"]["water_offline_enabled"] = False
        payload["alarms"]["water_fault_enabled"] = False
        payload["alarms"]["water_offline_reminder_limit"] = 3
        payload["report"]["enabled"] = True
        self.assertEqual(self.client.put(owner_url, base_url=public,
                         headers=proxy, json=payload).status_code, 401)
        login = self.client.post("/api/v1/auth/login", base_url=public,
                                 headers=proxy, json={"password": PASSWORD})
        self.assertEqual(login.status_code, 200)
        self.assertEqual(self.client.put(owner_url, base_url=public,
                         headers=proxy, json=payload).status_code, 403)
        headers = {**proxy, "X-CSRF-Token": login.get_json()["csrf_token"]}
        invalid = {**payload, "alarms": {**payload["alarms"], "critical_water_in": 11}}
        self.assertEqual(self.client.put(owner_url, base_url=public,
                         headers=headers, json=invalid).status_code, 400)
        self.assertEqual(self.client.get(url, base_url=public).get_json()["report_revision"], 0)
        response = self.client.put(owner_url, base_url=public, headers=headers, json=payload)
        self.assertEqual(response.status_code, 200)
        self.assertEqual(self.client.get(url, base_url=public).get_json(), response.get_json())
        self.assertEqual(self.client.put(owner_url, base_url=public,
                         headers=headers, json=payload).status_code, 409)
        self.monitor.refresh_settings(self.monitor.next_settings_read)
        self.assertFalse(self.monitor.alarm.high_enabled)
        self.assertTrue(self.monitor.alarm.critical_enabled)
        self.assertFalse(self.monitor.settings["water_offline_enabled"])
        self.assertFalse(self.monitor.settings["water_fault_enabled"])
        self.assertEqual(self.monitor.settings["water_offline_reminder_limit"], 3)
        notices = self.monitor.db.execute(
            "SELECT message FROM owner_activity_notices ORDER BY id"
        ).fetchall()
        self.assertEqual(len(notices), 3)
        self.assertIn("high_enabled", notices[1][0])

    def test_extended_environment_offline_alert_and_recovery(self):
        self.monitor.environment_offline = False
        stale = {"status": "stale", "data": {}, "age_seconds": 3599.0}
        self.assertIsNone(self.monitor.evaluate_environment(stale, 4000))
        self.assertEqual(self.monitor.evaluate_environment(stale, 4001), "environment_offline")
        self.assertIsNone(self.monitor.evaluate_environment(stale, 4100))
        self.monitor.save(("environment_offline",))
        database = Path(self.monitor.db.execute("PRAGMA database_list").fetchone()[2])
        reopened = Monitor(database)
        self.addCleanup(reopened.db.close)
        self.assertTrue(reopened.environment_offline)
        fresh = {"status": "ok", "data": {"temperature_f": 65}}
        self.assertEqual(self.monitor.evaluate_environment(fresh, 4101), "environment_restored")
        self.assertIsNone(self.monitor.evaluate_environment(fresh, 4102))

    def test_status_schedule_short_month_and_dst(self):
        defaults = status_schedule.DEFAULT
        monthly = {**defaults, "cadence": "monthly", "month_day": 31}
        spring = {**defaults, "cadence": "daily", "time": "02:30"}
        fall = {**defaults, "cadence": "daily", "time": "01:30"}
        for settings, now, due in [
            (monthly, "2026-02-18T12:00:00-05:00", "2026-02-28T08:00:00-05:00"),
            (spring, "2026-03-08T00:30:00-05:00", "2026-03-08T03:30:00-04:00"),
            (fall, "2026-11-01T00:30:00-04:00", "2026-11-01T01:30:00-04:00"),
            (fall, "2026-11-01T01:10:00-05:00", "2026-11-02T01:30:00-05:00"),
        ]:
            with self.subTest(now=now):
                period = status_schedule.report_period(settings, datetime.fromisoformat(now))
                self.assertEqual(period["next_occurrence"], due)
                self.assertLess(period["comparison_start_epoch"], period["preview_start_epoch"])
                self.assertLess(period["preview_start_epoch"], period["preview_end_epoch"])


if __name__ == "__main__":
    unittest.main()
