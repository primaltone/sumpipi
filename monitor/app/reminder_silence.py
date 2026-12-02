"""Temporary silencing of routine high-water reminders."""

import time

from . import incidents


ALLOWED_MINUTES = (15, 30, 60)


def initialize(db):
    db.execute("""
        CREATE TABLE IF NOT EXISTS alarm_incident_silences (
            incident_id INTEGER PRIMARY KEY
                REFERENCES alarm_incidents(id),
            started_at REAL NOT NULL,
            expires_at REAL NOT NULL
        )
    """)

    db.execute("""
        CREATE TABLE IF NOT EXISTS alarm_suppressed_events (
            event_id INTEGER PRIMARY KEY
                REFERENCES alarm_events(id),
            incident_id INTEGER NOT NULL
                REFERENCES alarm_incidents(id),
            suppressed_at TEXT NOT NULL,
            reason TEXT NOT NULL
        )
    """)


def audit(db, incident_id, action):
    db.execute("""
        INSERT INTO alarm_incident_actions (
            incident_id, created_at, actor, action
        )
        VALUES (?, ?, ?, ?)
    """, (
        incident_id,
        incidents.timestamp(),
        "owner",
        action,
    ))


def start(db, incident_id, minutes, now=None):
    if type(minutes) is not int or minutes not in ALLOWED_MINUTES:
        raise ValueError("Invalid silence duration.")

    now = time.time() if now is None else now

    row = db.execute("""
        SELECT category, current_severity, recovered_at
        FROM alarm_incidents
        WHERE id=?
    """, (incident_id,)).fetchone()

    if row is None:
        raise LookupError("Incident not found.")

    if (
        row["category"] != "water"
        or row["current_severity"] != "high"
        or row["recovered_at"] is not None
    ):
        raise ValueError(
            "Only active high-water reminders may be silenced."
        )

    expires = now + minutes * 60

    db.execute("""
        INSERT INTO alarm_incident_silences (
            incident_id, started_at, expires_at
        )
        VALUES (?, ?, ?)
        ON CONFLICT(incident_id) DO UPDATE SET
            started_at=excluded.started_at,
            expires_at=excluded.expires_at
    """, (incident_id, now, expires))

    audit(db, incident_id, f"silence_{minutes}_minutes")

    return expires


def cancel(db, incident_id):
    cursor = db.execute("""
        DELETE FROM alarm_incident_silences
        WHERE incident_id=?
    """, (incident_id,))

    if cursor.rowcount:
        audit(db, incident_id, "cancel_silence")

    return bool(cursor.rowcount)


def reconcile(db):
    """Cancel silencing when an incident escalates or recovers."""

    db.execute("""
        DELETE FROM alarm_incident_silences
        WHERE incident_id IN (
            SELECT id FROM alarm_incidents
            WHERE recovered_at IS NOT NULL
               OR category != 'water'
               OR current_severity != 'high'
        )
    """)


def suppress(
    db, event_id, event, priority, mapping,
    now=None
):
    """Record suppression atomically with event creation."""

    if event != "reminder" or priority != "high":
        return False

    incident_id = mapping.get("water")

    if incident_id is None:
        return False

    now = time.time() if now is None else now

    row = db.execute("""
        SELECT 1
        FROM alarm_incident_silences s
        JOIN alarm_incidents i
          ON i.id=s.incident_id
        WHERE s.incident_id=?
          AND s.started_at <= ?
          AND s.expires_at > ?
          AND i.category='water'
          AND i.current_severity='high'
          AND i.recovered_at IS NULL
    """, (incident_id, now, now)).fetchone()

    if row is None:
        return False

    db.execute("""
        INSERT INTO alarm_suppressed_events (
            event_id, incident_id, suppressed_at, reason
        )
        VALUES (?, ?, ?, ?)
    """, (
        event_id,
        incident_id,
        incidents.timestamp(),
        "owner_reminder_silence",
    ))

    return True
