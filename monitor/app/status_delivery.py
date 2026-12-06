"""Deliver the latest eligible owner-enabled periodic report at most once."""

import json
import math
import sqlite3

from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path
from urllib.error import URLError
from urllib.parse import urlencode
from urllib.request import urlopen

from monitor.app import owner_notices, status_schedule
from monitor.notifications.ntfy import NotificationError, load_topic, notify


DATABASE = Path.home() / "data/sumppi-alarms.db"
DASHBOARD = "http://sumppi.tail78ec15.ts.net/"
PREPARE_LEAD_SECONDS = 120
REPORT_DATA_LAG_SECONDS = 180


def get_json(origin, path):
    with urlopen(origin + path, timeout=4) as response:
        return json.load(response)


def iso(epoch):
    return datetime.fromtimestamp(epoch, timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def local_time(epoch):
    return datetime.fromtimestamp(epoch, status_schedule.ZONE).strftime("%b %d %H:%M %Z")


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def pump_text(result):
    points = result.get("points")
    if not points:
        return "Unavailable"

    complete = (result.get("range_coverage") or {}).get("coverage_status") == "complete"
    recorded = any(p["activity_records"] > 0 or p["cycle_count"] > 0
                   or p["runtime_ms"] > 0 for p in points)
    if not (complete or recorded):
        return "Unknown (monitoring gap)"

    cycles = sum(p["cycle_count"] for p in points)
    minutes = sum(p["runtime_ms"] for p in points) / 60000
    gallons = sum(p["estimated_gallons"] for p in points)
    suffix = "" if complete else " recorded (incomplete coverage)"
    return f"{cycles:,} cycles, {minutes:,.1f} min, {gallons:,.0f} gal estimated{suffix}"


def sensor_text(sensor, fields):
    data = sensor.get("data") or {}
    status = sensor.get("status")
    if status not in ("ok", "stale"):
        return "Unavailable"
    values = [data.get(key) for key, _, _ in fields]
    if not all(finite(value) for value in values):
        return "Unavailable"

    text = ", ".join(f"{value:.{digits}f}{unit}"
                     for value, (_, digits, unit) in zip(values, fields))
    age = sensor.get("age_seconds")
    if finite(age):
        text += f" ({max(0, int(age))} s old)"
    if status == "stale":
        text += " (stale)"
    elif sensor.get("measurement_quality") == "suspect":
        text += " (suspect)"
    return text


def render_report(start, end, get=get_json):
    def history(a, b):
        params = urlencode({"start": iso(a), "end": iso(b), "resolution": "1d"})
        return get("http://127.0.0.1:8081", "/api/v1/pump/activity?" + params)

    def optional(origin, path):
        try:
            return get(origin, path)
        except (URLError, TimeoutError, ValueError):
            return {}

    current = pump_text(history(start, end))
    # Missing the whole pump result is a service problem. Wait for the API
    # before reserving the notification; real coverage gaps are reportable.
    if current == "Unavailable":
        raise ValueError("Pump history unavailable")
    try:
        prior = pump_text(history(start - (end - start), start))
    except (URLError, TimeoutError, ValueError):
        prior = "Unavailable"

    direct = "http://127.0.0.1:8081"
    live = optional(direct, "/api/v1/live")
    alarms = optional(direct, "/api/v1/alarms/status")
    cycle = optional("http://127.0.0.1:8082", "/index.php?last_cycle=1").get("last_cycle") or {}
    water = sensor_text(live.get("sump") or {}, (("water_height_in", 2, " in"),))
    env = sensor_text(live.get("environment") or {}, (
        ("temperature_f", 1, " °F"), ("humidity_percent", 1, "% RH"),
    ))
    active = alarms.get("active_alarms") if alarms.get("status") == "ok" else None
    last = "Unavailable"
    if finite(cycle.get("epoch")) and finite(cycle.get("duration")):
        last = f'{local_time(cycle["epoch"])} ({cycle["duration"]:.1f} s)'

    return "\n".join((
        f"Pump activity {local_time(start)} to {local_time(end)}",
        current,
        f"Previous equal-length interval: {prior}",
        f"Water: {water}",
        f"Environment: {env}",
        f"Last pump cycle: {last}",
        f"Active alarms: {active if type(active) is int else 'Unavailable'}",
        DASHBOARD,
    ))


def ensure_delivery_tables(db):
    columns = {row[1] for row in db.execute("PRAGMA table_info(status_report_deliveries)")}
    prepared = db.execute("""
        SELECT 1 FROM sqlite_master
        WHERE type='table' AND name='prepared_status_report'
    """).fetchone()
    if "data_end_epoch" in columns and prepared:
        return

    with db:
        db.execute("BEGIN IMMEDIATE")
        db.execute("""
            CREATE TABLE IF NOT EXISTS status_report_deliveries (
                occurrence_epoch INTEGER PRIMARY KEY,
                start_epoch INTEGER NOT NULL,
                schedule_revision INTEGER NOT NULL,
                outcome TEXT NOT NULL CHECK(outcome IN ('attempted', 'sent', 'unconfirmed')),
                sent_at TEXT,
                data_end_epoch INTEGER
            )
        """)
        columns = {row[1] for row in db.execute("PRAGMA table_info(status_report_deliveries)")}
        if "data_end_epoch" not in columns:
            db.execute("ALTER TABLE status_report_deliveries ADD COLUMN data_end_epoch INTEGER")
        db.execute("""
            CREATE TABLE IF NOT EXISTS prepared_status_report (
                id INTEGER PRIMARY KEY CHECK(id = 1),
                occurrence_epoch INTEGER NOT NULL,
                schedule_revision INTEGER NOT NULL,
                start_epoch INTEGER NOT NULL,
                data_end_epoch INTEGER NOT NULL,
                message TEXT NOT NULL
            )
        """)


def last_delivery_boundary(db):
    return db.execute("""
        SELECT MAX(COALESCE(data_end_epoch, occurrence_epoch))
        FROM status_report_deliveries WHERE outcome='sent'
    """).fetchone()[0]


def handled(db, settings, due):
    if settings["cadence"] == "daily":
        return status_schedule.daily_attempted(db, due.date())
    return db.execute("""
        SELECT 1 FROM status_report_deliveries WHERE occurrence_epoch=?
    """, (int(due.timestamp()),)).fetchone() is not None


def run_report(path, now, render=render_report, deliver=notify, check_channel=load_topic):
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=rw", uri=True, timeout=5)) as db:
        revision, settings, updated = status_schedule.read_settings(db)
        if not settings["enabled"] or not updated:
            return "disabled"

        ensure_delivery_tables(db)
        activated = datetime.fromisoformat(updated)
        due = status_schedule.latest_due(settings, now)
        same_day_save = (
            settings["cadence"] == "daily"
            and due.date() == activated.astimezone(status_schedule.ZONE).date()
        )
        eligible = due.timestamp() > activated.timestamp() or same_day_save
        already_handled = eligible and handled(db, settings, due)
        preparing = not eligible or already_handled
        if preparing:
            due = status_schedule.next_occurrence(settings, now)
            if (due.timestamp() - now.timestamp() > PREPARE_LEAD_SECONDS
                or handled(db, settings, due)):
                return "already handled" if already_handled else "not due"

        occurrence = int(due.timestamp())
        data_end = occurrence - REPORT_DATA_LAG_SECONDS
        previous = last_delivery_boundary(db)
        if previous is not None:
            start = previous
        else:
            initial = status_schedule.latest_due(settings, activated)
            if initial.timestamp() >= occurrence:
                prior_day = status_schedule.shift_schedule(due.date(), settings, -1)
                initial = status_schedule.occurrence(prior_day, settings)
            start = int(initial.timestamp()) - REPORT_DATA_LAG_SECONDS
        if start >= data_end:
            return "not due"

        identity = (occurrence, revision, start, data_end)
        cached = db.execute("""
            SELECT message FROM prepared_status_report
            WHERE id=1 AND occurrence_epoch=? AND schedule_revision=?
              AND start_epoch=? AND data_end_epoch=?
        """, identity).fetchone()
        if preparing and cached:
            return "prepared"

        message = cached[0] if cached else (
            render(start, data_end) + f"\nPrepared {local_time(now.timestamp())}"
        )
        if not preparing:
            check_channel("operations")
        with db:
            db.execute("BEGIN IMMEDIATE")
            if status_schedule.read_settings(db)[0] != revision:
                return "settings changed"
            if last_delivery_boundary(db) != previous:
                return "delivery boundary changed"
            if handled(db, settings, due):
                return "already handled"
            if preparing:
                db.execute("""
                    INSERT OR REPLACE INTO prepared_status_report
                    (id, occurrence_epoch, schedule_revision, start_epoch, data_end_epoch, message)
                    VALUES (1, ?, ?, ?, ?, ?)
                """, (*identity, message))
                return "prepared"
            claimed = db.execute("""
                INSERT INTO status_report_deliveries
                (occurrence_epoch, start_epoch, schedule_revision, data_end_epoch, outcome)
                VALUES (?, ?, ?, ?, 'attempted') ON CONFLICT(occurrence_epoch) DO NOTHING
            """, (occurrence, start, revision, data_end)).rowcount
            if not claimed:
                return "already handled"
            db.execute("DELETE FROM prepared_status_report WHERE occurrence_epoch <= ?", (occurrence,))

        # A lost response can mean ntfy already accepted the message.
        # Reserve before sending and never automatically resend that occurrence.
        try:
            deliver(message, title="SumpPi status report", channel="operations",
                    priority="default", attempts=1, timeout=5)
        except NotificationError:
            with db:
                db.execute("""
                    UPDATE status_report_deliveries SET outcome='unconfirmed'
                    WHERE occurrence_epoch=?
                """, (occurrence,))
            return "unconfirmed; this occurrence will not be retried"

        with db:
            db.execute("""
                UPDATE status_report_deliveries SET outcome='sent', sent_at=?
                WHERE occurrence_epoch=?
            """, (datetime.now(timezone.utc).isoformat(), occurrence))
        return "sent"


def main():
    failed = False
    # Dispatch a due report before unrelated owner activity delivery.
    try:
        print("Status report:", run_report(DATABASE, datetime.now(timezone.utc)))
    except (OSError, sqlite3.Error, ValueError, NotificationError) as exc:
        print(f"Status report deferred before completion ({type(exc).__name__})")
        failed = True

    try:
        sent = owner_notices.deliver_pending(DATABASE)
        if sent:
            print(f"Owner activity notices sent: {sent}")
    except (OSError, sqlite3.Error) as exc:
        print(f"Owner activity notices deferred ({type(exc).__name__})")
        failed = True

    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
