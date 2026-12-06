import json
import sqlite3
import tempfile
import unittest

from contextlib import closing
from datetime import datetime
from pathlib import Path

from monitor.app import status_delivery as delivery, status_schedule
from monitor.notifications.ntfy import NotificationError


class StatusDeliveryTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "alarm.db"
        self.messages = []
        self.intervals = []
        self.channel_checks = []
        with closing(self.connect()) as db, db:
            db.execute("""
                CREATE TABLE status_report_settings_history (
                    revision INTEGER PRIMARY KEY, settings_json TEXT, updated_at TEXT
                )
            """)

    def connect(self):
        return sqlite3.connect(self.path)

    def settings(self, changed="2026-01-01T07:00:00-05:00", **settings):
        record = {**status_schedule.DEFAULT, "cadence": "daily", "enabled": True, **settings}
        with closing(self.connect()) as db, db:
            db.execute("""
                INSERT INTO status_report_settings_history(settings_json, updated_at)
                VALUES (?, ?)
            """, (json.dumps(record), changed))

    def render(self, start, end):
        self.intervals.append((start, end))
        return "fixture report"

    def send(self, body, **kwargs):
        self.messages.append((body, kwargs))

    def tick(self, timestamp, render=None, send=None):
        return delivery.run_report(
            self.path, datetime.fromisoformat(timestamp), render or self.render,
            send or self.send, self.channel_checks.append,
        )

    def test_defaults_and_saved_legacy_schedules_never_send(self):
        stamp = "2026-01-02T08:04:00-05:00"
        self.assertEqual(self.tick(stamp), "disabled")
        with closing(self.connect()) as db, db:
            legacy = {k: v for k, v in status_schedule.DEFAULT.items() if k != "enabled"}
            db.execute("INSERT INTO status_report_settings_history VALUES (1, ?, ?)",
                       (json.dumps(legacy), stamp))
        self.assertEqual(self.tick(stamp), "disabled")
        self.assertEqual(self.messages, [])

    def test_daily_schedule_saved_two_minutes_ahead_starts_today(self):
        self.settings(changed="2026-01-02T08:00:19-05:00", time="08:02")
        with closing(self.connect()) as db:
            _, settings, _ = status_schedule.read_settings(db)
            before = status_schedule.owner_report_period(
                db, settings, datetime.fromisoformat("2026-01-02T08:00:19-05:00"),
            )
            self.assertEqual(before["next_occurrence"], "2026-01-02T08:02:00-05:00")
            pending = status_schedule.owner_report_period(
                db, settings, datetime.fromisoformat("2026-01-02T08:02:05-05:00"),
            )
            self.assertTrue(pending["due_today"])
            self.assertEqual(pending["next_occurrence"], before["next_occurrence"])
        self.assertEqual(self.tick("2026-01-02T08:00:19-05:00"), "prepared")
        self.assertEqual(self.tick("2026-01-02T08:01:59-05:00"), "prepared")
        self.assertEqual(len(self.intervals), 1)
        self.assertEqual(self.messages, [])

        def must_not_collect_at_send(start, end):
            self.fail("A prepared report must dispatch without collecting data again")

        self.assertEqual(self.tick("2026-01-02T08:02:00-05:00",
                                  render=must_not_collect_at_send), "sent")
        scheduled = int(datetime.fromisoformat("2026-01-02T08:02:00-05:00").timestamp())
        self.assertEqual(self.intervals[0][1], scheduled - delivery.REPORT_DATA_LAG_SECONDS)

    def test_saving_after_todays_time_keeps_todays_report(self):
        self.settings(changed="2026-01-02T08:01:00-05:00")
        self.assertEqual(self.tick("2026-01-02T08:01:01-05:00"), "sent")
        self.assertEqual(self.intervals[0][1]-self.intervals[0][0], 86400)

    def test_late_save_before_midnight_remains_eligible_after_midnight(self):
        self.settings(changed="2026-01-02T23:59:30-05:00", time="23:59")
        self.assertEqual(self.tick("2026-01-03T00:01:00-05:00"), "sent")

    def test_rescheduling_after_today_was_attempted_cannot_send_again(self):
        self.settings()
        self.assertEqual(self.tick("2026-01-02T08:02:00-05:00"), "sent")
        self.settings(changed="2026-01-02T08:20:00-05:00", time="09:00")
        with closing(self.connect()) as db:
            _, settings, _ = status_schedule.read_settings(db)
            upcoming = status_schedule.owner_report_period(
                db, settings, datetime.fromisoformat("2026-01-02T08:20:00-05:00"),
            )
            self.assertEqual(upcoming["next_occurrence"], "2026-01-03T09:00:00-05:00")
            self.assertFalse(upcoming["due_today"])
        self.assertEqual(self.tick("2026-01-02T09:02:00-05:00"), "already handled")
        self.assertEqual(len(self.messages), 1)
        self.assertEqual(self.tick("2026-01-03T09:02:00-05:00"), "sent")

    def test_weekly_save_after_its_time_keeps_existing_eligibility(self):
        self.settings(changed="2026-01-05T08:01:00-05:00", cadence="weekly")
        self.assertEqual(self.tick("2026-01-05T08:03:00-05:00"), "not due")
        self.assertEqual(self.messages, [])

    def test_restart_and_catch_up_use_last_successful_boundary(self):
        self.settings()
        self.assertEqual(self.tick("2026-01-02T08:02:00-05:00"), "sent")
        self.assertEqual(self.tick("2026-01-02T08:05:00-05:00"), "already handled")
        self.assertEqual(self.tick("2026-01-05T08:05:00-05:00"), "sent")
        self.assertEqual(len(self.messages), 2)
        self.assertEqual(self.intervals[0][1], self.intervals[1][0])
        self.assertEqual(self.intervals[1][1] - self.intervals[1][0], 3 * 86400)
        self.assertEqual(self.messages[1][1]["attempts"], 1)
        self.assertEqual(self.channel_checks, ["operations", "operations"])

    def test_first_delivery_after_missed_runs_covers_since_initial_boundary(self):
        self.settings(changed="2026-01-01T09:00:00-05:00")
        self.assertEqual(self.tick("2026-01-05T08:05:00-05:00"), "sent")
        self.assertEqual(self.intervals[0][1] - self.intervals[0][0], 4 * 86400)

    def test_prepared_payload_is_discarded_after_schedule_revision_changes(self):
        self.settings(changed="2026-01-02T07:00:00-05:00")
        self.assertEqual(self.tick("2026-01-02T07:58:00-05:00"), "prepared")
        self.settings(changed="2026-01-02T07:59:10-05:00", time="08:05")
        self.assertEqual(self.tick("2026-01-02T08:00:00-05:00"), "not due")
        self.assertEqual(self.messages, [])
        self.assertEqual(self.tick("2026-01-02T08:03:00-05:00"), "prepared")
        self.assertEqual(self.tick("2026-01-02T08:05:00-05:00"), "sent")
        self.assertEqual(len(self.intervals), 2)

    def test_legacy_delivery_boundary_migrates_without_losing_activity(self):
        self.settings()
        past = int(datetime.fromisoformat("2026-01-02T08:00:00-05:00").timestamp())
        with closing(self.connect()) as db, db:
            db.execute("""
                CREATE TABLE status_report_deliveries (
                    occurrence_epoch INTEGER PRIMARY KEY, start_epoch INTEGER,
                    schedule_revision INTEGER, outcome TEXT, sent_at TEXT
                )
            """)
            db.execute("INSERT INTO status_report_deliveries VALUES (?, ?, 1, 'sent', NULL)",
                       (past, past-86400))
        self.assertEqual(self.tick("2026-01-03T07:58:00-05:00"), "prepared")
        self.assertEqual(self.tick("2026-01-03T08:00:00-05:00"), "sent")
        self.assertEqual(self.intervals[0][0], past)
        self.assertEqual(self.intervals[0][1], past+86400-delivery.REPORT_DATA_LAG_SECONDS)

    def test_preflight_failure_can_retry_but_uncertain_delivery_cannot(self):
        self.settings()
        stamp = "2026-01-02T08:02:00-05:00"

        def missing(start, end):
            raise ValueError("Pump history unavailable")

        def uncertain(body, **kwargs):
            raise NotificationError("Lost reply")

        with self.assertRaises(ValueError):
            self.tick(stamp, render=missing)
        self.assertIn("unconfirmed", self.tick(stamp, send=uncertain))
        self.assertEqual(self.tick(stamp), "already handled")
        with closing(self.connect()) as db:
            self.assertEqual(db.execute(
                "SELECT outcome FROM status_report_deliveries"
            ).fetchall(), [("unconfirmed",)])

    def test_schedule_change_during_collection_prevents_send(self):
        self.settings()

        def changed(start, end):
            self.settings(changed="2026-01-02T08:02:00-05:00", enabled=False)
            return "outdated"

        self.assertEqual(self.tick("2026-01-02T08:02:00-05:00", render=changed), "settings changed")
        self.assertEqual(self.messages, [])

    def test_competing_trigger_sends_once(self):
        self.settings()
        stamp = "2026-01-02T08:02:00-05:00"

        def overlap(start, end):
            self.assertEqual(self.tick(stamp), "sent")
            return "duplicate"

        self.assertEqual(self.tick(stamp, render=overlap), "delivery boundary changed")
        self.assertEqual(len(self.messages), 1)

    def test_fall_back_does_not_send_at_second_local_occurrence(self):
        self.settings(time="01:30")
        self.assertEqual(self.tick("2026-11-01T01:32:00-04:00"), "sent")
        self.assertEqual(self.tick("2026-11-01T01:32:00-05:00"), "already handled")
        self.assertEqual(len(self.messages), 1)

    def test_report_labels_unknown_coverage_and_keeps_partial_counts(self):
        def api(origin, path):
            if "/pump/activity?" in path:
                return {"range_coverage":{"coverage_status":"partial"}, "points":[{
                    "activity_records": 2, "cycle_count": 2, "runtime_ms": 60000,
                    "estimated_gallons": 34,
                }]}
            if path == "/api/v1/live":
                return {"sump":{"status":"stale","age_seconds":92,"data":{"water_height_in":8.25}}}
            if path == "/api/v1/alarms/status":
                return {"status":"ok","active_alarms":1}
            return {"last_cycle":{"epoch": 1767358800,"duration":6.2}}

        report = delivery.render_report(1767272400, 1767358800, get=api)
        self.assertIn("2 cycles, 1.0 min, 34 gal estimated recorded (incomplete coverage)", report)
        self.assertIn("8.25 in (92 s old) (stale)", report)
        self.assertIn("6.2 s", report)
        self.assertIn("Active alarms: 1", report)
        points = [{"activity_records": 0, "cycle_count": 0, "runtime_ms": 0, "estimated_gallons": 0}]
        self.assertEqual(delivery.pump_text({"points": points}), "Unknown (monitoring gap)")
        self.assertTrue(delivery.pump_text({"points": points, "range_coverage": {
            "coverage_status": "complete",
        }}).startswith("0 cycles"))
