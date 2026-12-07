"""Independent production alarm monitoring."""

import json
import os
import signal
import sqlite3
import threading
import time

from pathlib import Path
from datetime import datetime

from .live_data import read_live_data, DEFAULT_LIVE_DIR
from .alarm_engine import AlarmEngine, AlarmState, load_config
from .pump_advisories import PumpAdvisories, Sample
from .sensor_quality import SensorQualityEngine, load_quality_config
from .dry_run import SampleTracker
from . import alarm_settings, incidents, reminder_silence

from monitor.notifications.ntfy import notify, NotificationError


ROOT = Path.home() / "data"
DATABASE = ROOT / "sumppi-alarms.db"

POLL_SECONDS = 0.2
REMINDER_SECONDS = 300

PRIORITIES = {
    "high_water": "high",
    "critical_water": "urgent",
    "sensor_fault": "urgent",
    "sensor_fault_reminder": "urgent",
    "monitoring_unavailable": "urgent",
    "monitoring_reminder": "urgent",
    "recovery": "default",
    "sensor_recovery": "default",
    "monitoring_restored": "default",
    "environment_offline": "high",
    "environment_restored": "default",
    "pump_ineffective": "high",
    "pump_ineffective_restored": "default",
    "pump_unusual": "high",
    "pump_unusual_restored": "default",
}


ALERT_SWITCHES = {
    "monitoring_unavailable": "water_offline_enabled",
    "monitoring_reminder": "water_offline_enabled",
    "monitoring_restored": "water_offline_enabled",
    "sensor_fault": "water_fault_enabled",
    "sensor_fault_reminder": "water_fault_enabled",
    "sensor_recovery": "water_fault_enabled",
}


def timestamp():
    return datetime.now().astimezone().isoformat()


def connect(path):
    db = sqlite3.connect(path, timeout=5)
    db.row_factory = sqlite3.Row
    db.execute("PRAGMA busy_timeout=5000")
    db.execute("PRAGMA foreign_keys=ON")
    return db


def initialize(path):
    path.parent.mkdir(parents=True, exist_ok=True)

    db = connect(path)

    db.execute("PRAGMA journal_mode=WAL")

    db.executescript("""
        CREATE TABLE IF NOT EXISTS alarm_state (
            id INTEGER PRIMARY KEY CHECK(id = 1),
            updated_at TEXT NOT NULL,
            state_json TEXT NOT NULL
        );

        CREATE TABLE IF NOT EXISTS alarm_events (
            id INTEGER PRIMARY KEY,
            timestamp TEXT NOT NULL,
            event TEXT NOT NULL,
            priority TEXT NOT NULL,
            message TEXT NOT NULL,
            state_json TEXT NOT NULL,
            delivered_at TEXT,
            attempts INTEGER NOT NULL DEFAULT 0,
            next_attempt REAL NOT NULL DEFAULT 0
        );

        CREATE INDEX IF NOT EXISTS idx_alarm_pending
        ON alarm_events(delivered_at, next_attempt);
    """)

    incidents.initialize(db)
    reminder_silence.initialize(db)
    db.commit()
    os.chmod(path, 0o640)

    return db


class Monitor:

    def __init__(self, database):
        self.db = initialize(database)

        self.base_config = load_config()
        self.alarm = AlarmEngine(self.base_config)
        self.settings = alarm_settings.defaults()
        self.settings_revision = None
        self.next_settings_read = 0
        self.environment_offline = False
        self.environment_bad_since = None
        self.pump_advisories = None
        self.pump_active = {"ineffective": False, "unusual": False}
        self.refresh_settings(time.monotonic())
        self.quality = SensorQualityEngine(
            load_quality_config()
        )

        self.tracker = SampleTracker()

        self.unavailable = False
        self.bad_since = None
        self.good_since = None
        self.last_loss_event = None
        self.loss_reminders = 0

        self.status = "starting"
        self.height = None
        self.last_save = 0
        self.incident_peak = None

        row = self.db.execute(
            "SELECT state_json FROM alarm_state WHERE id=1"
        ).fetchone()

        if row:
            state = json.loads(row["state_json"])
            now = time.monotonic()

            self.alarm.state = AlarmState(
                state["water_alarm"]
            )

            self.alarm.last_event_time = (
                now - REMINDER_SECONDS
            )

            self.quality.fault_active = bool(
                state["sensor_fault"]
            )

            if self.quality.fault_active:
                self.quality.fault_started_at = now
                self.quality.last_event_time = (
                    now - REMINDER_SECONDS
                )

            self.environment_offline = state.get("environment_offline") is True
            for key in self.pump_active:
                self.pump_active[key] = (
                    self.settings[f"pump_{key}_enabled"] and state.get(f"pump_{key}") is True
                )

            self.unavailable = bool(
                state["monitoring_unavailable"]
            )

            if self.unavailable:
                self.last_loss_event = now
                self.loss_reminders = state.get("water_offline_reminders_sent", 0)

    def refresh_settings(self, now):
        if now < self.next_settings_read:
            return
        self.next_settings_read = now + 5
        try:
            revision, settings = alarm_settings.read(self.db, self.base_config)
            if revision != self.settings_revision:
                self.alarm.config = alarm_settings.validate(settings, self.base_config)
                self.alarm.high_enabled = settings["high_enabled"]
                self.alarm.critical_enabled = settings["critical_enabled"]
                self.alarm.reset_confirmations()
                pump_keys = (
                    "pump_ineffective_enabled", "pump_ineffective_attempts", "pump_ineffective_drawdown_in",
                    "pump_unusual_enabled", "pump_unusual_cycles", "pump_unusual_runtime_seconds",
                )
                if self.pump_advisories is None or any(settings[key] != self.settings[key] for key in pump_keys):
                    self.pump_advisories = PumpAdvisories(
                        cycle_limit=settings["pump_unusual_cycles"],
                        runtime_limit=settings["pump_unusual_runtime_seconds"],
                        attempts=settings["pump_ineffective_attempts"],
                        drawdown=settings["pump_ineffective_drawdown_in"],
                    )
                    for key in self.pump_active:
                        if not settings[f"pump_{key}_enabled"]:
                            self.pump_active[key] = False
                self.settings_revision = revision
                self.settings = settings
        except (sqlite3.Error, ValueError) as exc:
            print(f"Alarm settings read failed: {exc}", flush=True)

    def evaluate_environment(self, sensor, now):
        if not self.settings["offline_enabled"]:
            self.environment_bad_since = None
            self.environment_offline = False
            return None

        if sensor["status"] == "ok" and sensor["data"] is not None:
            self.environment_bad_since = None
            if self.environment_offline:
                self.environment_offline = False
                return "environment_restored"
            return None

        if self.environment_bad_since is None:
            age = sensor.get("age_seconds") if sensor["status"] == "stale" else None
            self.environment_bad_since = now - max(0, age or 0)
        if (not self.environment_offline
            and now - self.environment_bad_since >= self.settings["offline_minutes"] * 60):
            self.environment_offline = True
            return "environment_offline"
        return None

    def evaluate_pump(self, sample, now, usable):
        if self.pump_advisories is None:
            return []
        if not usable:
            self.pump_advisories.break_coverage()
            return []
        if not (self.settings["pump_ineffective_enabled"] or self.settings["pump_unusual_enabled"]):
            return []
        try:
            value = Sample(now, sample["water_height_in"], sample["pump_cycles"],
                           float(sample["pump_runtime_seconds"]))
        except (KeyError, TypeError, ValueError, OverflowError):
            self.pump_advisories.break_coverage()
            return []
        events = []
        for key, active in self.pump_advisories.observe(value).items():
            if active is None or not self.settings[f"pump_{key}_enabled"]:
                continue
            if active != self.pump_active[key]:
                self.pump_active[key] = active
                events.append(f"pump_{key}" if active else f"pump_{key}_restored")
        return events

    def snapshot(self):
        return {
            "schema_version": 1,
            "water_alarm": self.alarm.state.value,
            "sensor_fault": self.quality.fault_active,
            "monitoring_unavailable": self.unavailable,
            "water_offline_reminders_sent": self.loss_reminders,
            "sensor_status": self.status,
            "environment_offline": self.environment_offline,
            "water_height_in": self.height,
            "pump_ineffective": self.pump_active["ineffective"],
            "pump_unusual": self.pump_active["unusual"],
        }

    def save(self, events=()):
        state = json.dumps(
            self.snapshot(), allow_nan=False
        )

        now = timestamp()

        # Persist state and corresponding events atomically.
        with self.db:
            self.db.execute("""
                INSERT INTO alarm_state
                    (id, updated_at, state_json)
                VALUES (1, ?, ?)
                ON CONFLICT(id) DO UPDATE SET
                    updated_at=excluded.updated_at,
                    state_json=excluded.state_json
            """, (now, state))

            incident_mapping = incidents.synchronize(
                self.db,
                self.snapshot(),
                now,
                events,
                self.incident_peak,
                plausible_limit=(
                    self.quality.config.suspect_water_height_in
                ),
            )

            reminder_silence.reconcile(self.db)

            for event in events:
                priority = PRIORITIES.get(event, "high")

                if event == "reminder":
                    priority = (
                        "urgent"
                        if self.alarm.state
                            == AlarmState.CRITICAL
                        else "high"
                    )

                messages = {
                    "high_water": "High water confirmed",
                    "critical_water": "CRITICAL WATER LEVEL",
                    "sensor_fault": (
                        "Suspect water sensor readings. "
                        "Flooding cannot be ruled out"
                    ),
                    "sensor_fault_reminder": (
                        "Water sensor fault persists"
                    ),
                    "monitoring_unavailable": (
                        "Water monitoring unavailable"
                    ),
                    "monitoring_reminder": (
                        "Water monitoring remains unavailable"
                    ),
                    "monitoring_restored": (
                        "Water monitoring restored"
                    ),
                    "recovery": "Water level recovered",
                    "sensor_recovery": "Water sensor recovered",
                    "environment_offline": "Temperature and humidity sensor offline",
                    "environment_restored": "Temperature and humidity sensor readings restored",
                    "pump_ineffective": "Repeated pump cycles are not lowering the water level",
                    "pump_ineffective_restored": "Water drawdown recovered after ineffective pumping",
                    "pump_unusual": "Pump use exceeded the configured 15-minute cycle or runtime limit",
                    "pump_unusual_restored": "Pump use returned below its configured limits",
                    "reminder": (
                        "Active water alarm: "
                        + self.alarm.state.value
                    ),
                }

                message = messages[event]

                if self.height is not None and not event.startswith("environment_"):
                    message += (
                        f". Reported height: "
                        f"{self.height:.2f} inches"
                    )

                message += f". Event time: {now}"

                cursor = self.db.execute("""
                    INSERT INTO alarm_events (
                        timestamp, event, priority,
                        message, state_json
                    )
                    VALUES (?, ?, ?, ?, ?)
                """, (
                    now, event, priority,
                    message, state
                ))

                incidents.link_event(
                    self.db,
                    cursor.lastrowid,
                    event,
                    incident_mapping,
                )

                suppressed = reminder_silence.suppress(
                    self.db,
                    cursor.lastrowid,
                    event,
                    priority,
                    incident_mapping,
                )

                if suppressed:
                    print(
                        f"Notification {cursor.lastrowid} "
                        "suppressed by owner reminder silence",
                        flush=True,
                    )

                print(
                    f"{now} ALARM {event}: {message}",
                    flush=True
                )

        self.incident_peak = None
        self.last_save = time.monotonic()

    def evaluate(self, sensor, now, environment=None):
        self.refresh_settings(now)
        events = []
        if environment is not None:
            event = self.evaluate_environment(environment, now)
            if event:
                events.append(event)

        changed, status = self.tracker.observe(
            sensor, now
        )

        self.status = status

        sample = sensor["data"]
        fresh = status == "ok" and sample is not None

        height = (
            sample["water_height_in"]
            if fresh else None
        )

        self.height = height

        # Negative measurements cannot clear alarms.
        usable_input = (
            fresh and height is not None and height >= 0
        )

        if usable_input:
            self.bad_since = None

            if changed:
                if self.good_since is None:
                    self.good_since = now

                if (
                    self.unavailable
                    and now - self.good_since
                        >= self.settings["water_offline_recovery_seconds"]
                ):
                    self.unavailable = False
                    self.loss_reminders = 0
                    self.last_loss_event = None
                    events.append("monitoring_restored")

        else:
            self.good_since = None

            if self.bad_since is None:
                self.bad_since = now

            if (
                not self.unavailable
                and now - self.bad_since >= self.settings["water_offline_delay_seconds"]
            ):
                self.unavailable = True
                self.last_loss_event = now
                events.append("monitoring_unavailable")

            else:
                limit = self.settings["water_offline_reminder_limit"]
                if (
                    self.unavailable
                    and self.settings["water_offline_enabled"]
                    and self.last_loss_event is not None
                    and now - self.last_loss_event >= self.settings["water_offline_reminder_seconds"]
                    and (limit is None or self.loss_reminders < limit)
                ):
                    self.last_loss_event = now
                    self.loss_reminders += 1
                    events.append("monitoring_reminder")

        if not usable_input or changed:
            result = self.quality.evaluate(
                sample_id=self.tracker.sequence,
                water_height_in=height,
                fresh=usable_input,
                now=now,
            )

            if result.event:
                events.append(result.event)
            if changed or not result.usable_for_alarm:
                events.extend(self.evaluate_pump(sample, now, result.usable_for_alarm))

            alarm = self.alarm.evaluate(
                sample_id=self.tracker.sequence,
                water_height_in=height,
                fresh=result.usable_for_alarm,
                now=now,
            )

            if alarm:
                events.append(alarm.kind)

            if (
                result.new_sample
                and result.usable_for_alarm
                and self.alarm.state != AlarmState.NORMAL
                and incidents.plausible_height(
                    height,
                    self.quality.config.suspect_water_height_in,
                )
            ):
                self.incident_peak = (
                    height
                    if self.incident_peak is None
                    else max(self.incident_peak, height)
                )

        if events or now - self.last_save >= 5:
            self.save([
                event for event in events
                if event not in ALERT_SWITCHES or self.settings[ALERT_SWITCHES[event]]
            ])

        return events


def deliver(database, stopping):
    db = connect(database)

    try:
        while not stopping.is_set():

            row = db.execute("""
                SELECT *
                FROM alarm_events
                WHERE delivered_at IS NULL
                  AND next_attempt <= ?
                  AND NOT EXISTS (
                      SELECT 1
                      FROM alarm_suppressed_events s
                      WHERE s.event_id=alarm_events.id
                  )
                ORDER BY
                    CASE priority
                        WHEN 'urgent' THEN 0
                        WHEN 'high' THEN 1
                        ELSE 2
                    END,
                    id
                LIMIT 1
            """, (time.time(),)).fetchone()

            if row is None:
                stopping.wait(1)
                continue

            try:
                notify(
                    row["message"]
                    + f" [Event {row['id']}]",
                    title="SumpPi Alarm",
                    channel="operations",
                    priority=row["priority"],
                    attempts=1,
                    timeout=5,
                )

            except NotificationError:
                delay = min(
                    300,
                    5 * 2 ** min(row["attempts"], 6)
                )

                with db:
                    db.execute("""
                        UPDATE alarm_events
                        SET attempts=attempts+1,
                            next_attempt=?
                        WHERE id=?
                    """, (
                        time.time() + delay,
                        row["id"]
                    ))

                print(
                    f"Notification {row['id']} "
                    f"pending retry in {delay}s",
                    flush=True
                )

            else:
                with db:
                    db.execute("""
                        UPDATE alarm_events
                        SET delivered_at=?,
                            attempts=attempts+1
                        WHERE id=?
                    """, (timestamp(), row["id"]))

                print(
                    f"Notification {row['id']} "
                    "accepted by server",
                    flush=True
                )

    finally:
        db.close()


def main():
    os.umask(0o027)

    stopping = threading.Event()

    def stop(*args):
        stopping.set()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    monitor = Monitor(DATABASE)
    monitor.save()

    worker = threading.Thread(
        target=deliver,
        args=(DATABASE, stopping),
        daemon=True
    )

    worker.start()

    print(
        "Production alarm monitoring started",
        flush=True
    )

    try:
        while not stopping.is_set():

            if not worker.is_alive():
                raise RuntimeError(
                    "Notification worker stopped"
                )

            data = read_live_data(DEFAULT_LIVE_DIR)

            monitor.evaluate(
                data["sump"], time.monotonic(), data["environment"]
            )

            stopping.wait(POLL_SECONDS)

    finally:
        stopping.set()
        monitor.status = "stopped"
        monitor.save()
        worker.join(timeout=7)
        monitor.db.close()


if __name__ == "__main__":
    main()
