"""Persistent alarm incident lifecycle.

Detection remains owned by the existing alarm engines.
Incident storage never clears or modifies detector state.
"""

import math

from datetime import datetime, timezone


CATEGORIES = {
    "water": ("high", "critical"),
    "sensor": ("critical",),
    "monitoring": ("critical",),
}

SEVERITY = {
    "high": 1,
    "critical": 2,
}


SCHEMA = (
    """
    CREATE TABLE IF NOT EXISTS alarm_incidents (
        id INTEGER PRIMARY KEY,
        category TEXT NOT NULL
            CHECK(category IN (
                'water', 'sensor', 'monitoring'
            )),
        started_at TEXT NOT NULL,
        updated_at TEXT NOT NULL,
        recovered_at TEXT,
        current_severity TEXT NOT NULL
            CHECK(current_severity IN (
                'high', 'critical'
            )),
        highest_severity TEXT NOT NULL
            CHECK(highest_severity IN (
                'high', 'critical'
            )),
        peak_water_height_in REAL,
        acknowledged_at TEXT,
        acknowledged_by TEXT,
        origin TEXT NOT NULL
            CHECK(origin IN (
                'detected', 'restored'
            ))
    )
    """,
    """
    CREATE UNIQUE INDEX IF NOT EXISTS
        idx_incident_active_category
    ON alarm_incidents(category)
    WHERE recovered_at IS NULL
    """,
    """
    CREATE TABLE IF NOT EXISTS alarm_incident_notes (
        id INTEGER PRIMARY KEY,
        incident_id INTEGER NOT NULL
            REFERENCES alarm_incidents(id),
        created_at TEXT NOT NULL,
        author TEXT NOT NULL,
        note TEXT NOT NULL
    )
    """,
    """
    CREATE TABLE IF NOT EXISTS alarm_incident_events (
        event_id INTEGER PRIMARY KEY
            REFERENCES alarm_events(id),
        incident_id INTEGER NOT NULL
            REFERENCES alarm_incidents(id)
    )
    """,
    """
    CREATE INDEX IF NOT EXISTS idx_incident_events
    ON alarm_incident_events(incident_id)
    """,
)


EVENT_CATEGORY = {
    "high_water": "water",
    "critical_water": "water",
    "reminder": "water",
    "recovery": "water",
    "sensor_fault": "sensor",
    "sensor_fault_reminder": "sensor",
    "sensor_recovery": "sensor",
    "monitoring_unavailable": "monitoring",
    "monitoring_reminder": "monitoring",
    "monitoring_restored": "monitoring",
}


def timestamp():
    return datetime.now(timezone.utc).isoformat()


def initialize(db):
    """Add incident storage without altering existing tables."""
    for statement in SCHEMA:
        db.execute(statement)

    db.execute("""
        CREATE TABLE IF NOT EXISTS alarm_incident_actions (
            id INTEGER PRIMARY KEY,
            incident_id INTEGER NOT NULL
                REFERENCES alarm_incidents(id),
            created_at TEXT NOT NULL,
            actor TEXT NOT NULL,
            action TEXT NOT NULL
        )
    """)



def active_incidents(db):
    return db.execute("""
        SELECT *
        FROM alarm_incidents
        WHERE recovered_at IS NULL
        ORDER BY id
    """).fetchall()


def plausible_height(value, limit=32):
    return (
        isinstance(value, (float, int))
        and not isinstance(value, bool)
        and math.isfinite(value)
        and 0 <= value < limit
    )


def synchronize(
    db, state, now, events=(), peak=None,
    plausible_limit=32,
):
    """Synchronize incidents with authoritative detector state.

    Caller owns the transaction. Returns category-to-incident
    mapping, including incidents recovered in this transaction.
    """

    desired = {
        "water": (
            state["water_alarm"]
            if state["water_alarm"] in ("high", "critical")
            else None
        ),
        "sensor": (
            "critical" if state["sensor_fault"] else None
        ),
        "monitoring": (
            "critical"
            if state["monitoring_unavailable"]
            else None
        ),
    }

    existing = {
        row["category"]: row
        for row in active_incidents(db)
    }

    mapping = {}

    for category, severity in desired.items():

        previous = existing.get(category)

        height = (
            peak
            if category == "water"
            and plausible_height(peak, plausible_limit)
            else None
        )

        if previous is None:

            if severity is None:
                continue

            activation = {
                "water": {"high_water", "critical_water"},
                "sensor": {"sensor_fault"},
                "monitoring": {"monitoring_unavailable"},
            }[category]

            origin = (
                "detected"
                if activation.intersection(events)
                else "restored"
            )

            cursor = db.execute("""
                INSERT INTO alarm_incidents (
                    category, started_at, updated_at,
                    current_severity, highest_severity,
                    peak_water_height_in, origin
                )
                VALUES (?, ?, ?, ?, ?, ?, ?)
            """, (
                category, now, now,
                severity, severity, height, origin
            ))

            mapping[category] = cursor.lastrowid
            continue

        incident_id = previous["id"]
        mapping[category] = incident_id

        if severity is None:

            db.execute("""
                UPDATE alarm_incidents
                SET recovered_at=?, updated_at=?,
                    peak_water_height_in=CASE
                        WHEN ? IS NULL
                            THEN peak_water_height_in
                        WHEN peak_water_height_in IS NULL
                            THEN ?
                        ELSE MAX(peak_water_height_in, ?)
                    END
                WHERE id=?
            """, (
                now, now, height, height, height,
                incident_id
            ))

            continue

        highest = previous["highest_severity"]

        if SEVERITY[severity] > SEVERITY[highest]:
            highest = severity

        escalated = (
            SEVERITY[severity]
            > SEVERITY[previous["current_severity"]]
        )

        previous_peak = previous["peak_water_height_in"]

        if height is None:
            height = previous_peak
        elif previous_peak is not None:
            height = max(height, previous_peak)

        if (
            severity == previous["current_severity"]
            and height == previous_peak
            and not escalated
        ):
            continue

        db.execute("""
            UPDATE alarm_incidents
            SET updated_at=?,
                current_severity=?,
                highest_severity=?,
                peak_water_height_in=?,
                acknowledged_at=CASE
                    WHEN ? THEN NULL
                    ELSE acknowledged_at END,
                acknowledged_by=CASE
                    WHEN ? THEN NULL
                    ELSE acknowledged_by END
            WHERE id=?
        """, (
            now, severity, highest, height,
            escalated, escalated, incident_id
        ))

    return mapping


def link_event(db, event_id, event, mapping):

    category = EVENT_CATEGORY.get(event)
    incident_id = mapping.get(category)

    if incident_id is None:
        return

    db.execute("""
        INSERT INTO alarm_incident_events (
            event_id, incident_id
        )
        VALUES (?, ?)
    """, (event_id, incident_id))


def acknowledge(db, incident_id, actor, now=None):
    """Storage operation; authorization belongs to caller."""

    if not isinstance(actor, str) or not actor.strip():
        raise ValueError("Acknowledgment actor required.")

    cursor = db.execute("""
        UPDATE alarm_incidents
        SET acknowledged_at=?, acknowledged_by=?
        WHERE id=?
          AND recovered_at IS NULL
          AND acknowledged_at IS NULL
    """, (
        now or timestamp(),
        actor.strip(),
        incident_id,
    ))

    return cursor.rowcount == 1


def add_note(db, incident_id, actor, note, now=None):
    """Append an incident note; authorization belongs to caller."""

    if not isinstance(actor, str) or not actor.strip():
        raise ValueError("Note author required.")

    if not isinstance(note, str):
        raise ValueError("Note must be text.")

    note = note.strip()

    if not note or len(note) > 2000:
        raise ValueError("Note must contain 1-2000 characters.")

    if db.execute("""
        SELECT id FROM alarm_incidents WHERE id=?
    """, (incident_id,)).fetchone() is None:
        raise ValueError("Unknown incident.")

    cursor = db.execute("""
        INSERT INTO alarm_incident_notes (
            incident_id, created_at, author, note
        )
        VALUES (?, ?, ?, ?)
    """, (
        incident_id, now or timestamp(),
        actor.strip(), note
    ))

    return cursor.lastrowid
