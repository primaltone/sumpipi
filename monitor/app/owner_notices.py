"""Durable owner activity notices, separate from safety notifications."""

import sqlite3
import time

from contextlib import closing
from datetime import datetime
from pathlib import Path

from monitor.app.status_schedule import ZONE
from monitor.notifications.ntfy import NotificationError, notify


DATABASE = Path.home() / "data/sumppi-alarms.db"
DAYS = ("Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday")


def connection(path):
    return sqlite3.connect(Path(path).resolve().as_uri() + "?mode=rw", uri=True, timeout=3)


def enqueue(db, message):
    db.execute("""
        CREATE TABLE IF NOT EXISTS owner_activity_notices (
            id INTEGER PRIMARY KEY,
            created_at TEXT NOT NULL,
            message TEXT NOT NULL,
            sent_at TEXT,
            attempts INTEGER NOT NULL DEFAULT 0,
            next_attempt REAL NOT NULL DEFAULT 0
        )
    """)
    db.execute("""
        INSERT INTO owner_activity_notices(created_at, message) VALUES (?, ?)
    """, (datetime.now(ZONE).isoformat(timespec="seconds"), message))


def public_sign_in(path):
    with closing(connection(path)) as db, db:
        db.execute("BEGIN IMMEDIATE")
        enqueue(db, "Successful owner sign-in from the public dashboard.")


def settings_change(db, previous, current, mode):
    def describe(settings):
        cadence = settings["cadence"]
        when = ""
        if cadence == "weekly":
            when = f" on {DAYS[settings['weekday'] - 1]}"
        elif cadence == "monthly":
            when = f" on day {settings['month_day']}"
        enabled = "enabled" if settings["enabled"] else "disabled"
        return f"{cadence}{when} at {settings['time']} Eastern, delivery {enabled}"

    inactive = []
    if current["cadence"] != "weekly" and previous["weekday"] != current["weekday"]:
        inactive.append(f"Saved weekday: {DAYS[previous['weekday'] - 1]} → {DAYS[current['weekday'] - 1]}")
    if current["cadence"] != "monthly" and previous["month_day"] != current["month_day"]:
        inactive.append(f"Saved month day: {previous['month_day']} → {current['month_day']}")
    enqueue(db, "\n".join((
        f"Owner changed periodic status report settings from the {mode} dashboard.",
        "Before: " + describe(previous),
        "After: " + describe(current),
        *inactive,
    )))


def deliver_pending(path, send=notify, limit=3):
    with closing(connection(path)) as db:
        if not db.execute("""
            SELECT 1 FROM sqlite_master WHERE name='owner_activity_notices' AND type='table'
        """).fetchone():
            return 0

        sent = 0
        for _ in range(limit):
            now = time.time()
            with db:
                db.execute("BEGIN IMMEDIATE")
                row = db.execute("""
                    SELECT id, created_at, message, attempts
                    FROM owner_activity_notices
                    WHERE sent_at IS NULL AND next_attempt <= ?
                    ORDER BY id
                    LIMIT 1
                """, (now,)).fetchone()
                if row is None:
                    break
                notice_id, created, message, attempts = row
                retry = min(3600, 60 * 2 ** min(attempts, 6))
                db.execute("""
                    UPDATE owner_activity_notices
                    SET attempts=attempts+1, next_attempt=?
                    WHERE id=?
                """, (now + retry, notice_id))

            try:
                send(f"{message}\n{created}\n[Owner activity {notice_id}]",
                     title="SumpPi owner activity", channel="operations",
                     priority="default", attempts=1, timeout=4)
            except NotificationError:
                continue

            with db:
                db.execute("UPDATE owner_activity_notices SET sent_at=? WHERE id=?",
                           (datetime.now(ZONE).isoformat(timespec="seconds"), notice_id))
            sent += 1
        return sent
