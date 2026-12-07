"""Read-only production alarm status and history."""

import json
import sqlite3

from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path

from flask import Blueprint, jsonify, request, current_app


blueprint = Blueprint(
    "alarms", __name__,
    url_prefix="/api/v1/alarms"
)

STALE_SECONDS = 20


def connect():
    path = Path(current_app.config.get(
        "ALARM_DATABASE",
        Path.home() / "data/sumppi-alarms.db"
    ))

    db = sqlite3.connect(
        path.resolve().as_uri() + "?mode=ro",
        uri=True,
        timeout=2
    )

    db.row_factory = sqlite3.Row
    db.execute("PRAGMA query_only=ON")
    return db


def suppression_available(db):
    return db.execute("""
        SELECT 1 FROM sqlite_master
        WHERE type='table'
          AND name='alarm_suppressed_events'
    """).fetchone() is not None


@blueprint.get("/configuration")
def configuration():
    """Public settings only. Delivery history and owner data stay private."""
    from monitor.app import alarm_settings, status_schedule

    try:
        with closing(connect()) as db, db:
            alarm_revision, alarms = alarm_settings.read(db)
            report_revision, report, _ = status_schedule.read_settings(db)
        return jsonify({
            "schema_version": 1, "alarm_revision": alarm_revision,
            "alarms": alarms, "report_revision": report_revision, "report": report,
        })
    except (sqlite3.Error, OSError, ValueError):
        return jsonify({
            "schema_version": 1,
            "error": {"message": "Alarm settings unavailable."},
        }), 503


@blueprint.get("/status")
def status():

    result = {
        "schema_version": 1,
        "status": "unavailable",
        "state": None,
        "updated_at": None,
        "age_seconds": None,
        "pending_notifications": None,
        "active_alarms": None,
        "last_notification": None,
    }

    try:
        with closing(connect()) as db:

            row = db.execute("""
                SELECT updated_at, state_json
                FROM alarm_state WHERE id=1
            """).fetchone()

            if row is None:
                return jsonify(result)

            state = json.loads(row["state_json"])

            age = (
                datetime.now(timezone.utc)
                - datetime.fromisoformat(
                    row["updated_at"]
                )
            ).total_seconds()

            pending_sql = """
                SELECT COUNT(*) FROM alarm_events
                WHERE delivered_at IS NULL
            """

            if suppression_available(db):
                pending_sql += """
                    AND NOT EXISTS (
                        SELECT 1 FROM alarm_suppressed_events s
                        WHERE s.event_id=alarm_events.id
                    )
                """

            result.update({
                "state": state,
                "updated_at": row["updated_at"],
                "age_seconds": age,
                "pending_notifications": db.execute(
                    pending_sql
                ).fetchone()[0],
                "active_alarms": (
                    int(state["water_alarm"] != "normal")
                    + int(state["sensor_fault"])
                    + int(state["monitoring_unavailable"])
                    + int(state.get("environment_offline") is True)
                    + int(state.get("pump_ineffective") is True)
                    + int(state.get("pump_unusual") is True)
                )
            })

            latest = db.execute("""
                SELECT id, event, timestamp, delivered_at
                FROM alarm_events
                WHERE delivered_at IS NOT NULL
                  AND event != 'notification_test'
                ORDER BY delivered_at DESC, id DESC
                LIMIT 1
            """).fetchone()

            if latest:
                result["last_notification"] = dict(latest)

            if age < -5 or age > STALE_SECONDS:
                result["status"] = "stale"

            elif state["sensor_status"] in (
                "stopped", "starting"
            ):
                result["status"] = "unavailable"

            else:
                result["status"] = "ok"

    except (
        sqlite3.Error, OSError, ValueError,
        KeyError, TypeError
    ):
        result["status"] = "unavailable"

    return jsonify(result)


PUBLIC_EVENT_LABELS = {
    "high_water": "High water level",
    "critical_water": "Critical water level",
    "sensor_fault": "Water sensor fault",
    "monitoring_unavailable": "Water monitoring lost",
    "recovery": "Water level recovered",
    "sensor_recovery": "Water sensor recovered",
    "monitoring_restored": "Water monitoring restored",
    "environment_offline": "Temperature and humidity sensor offline",
    "environment_restored": "Temperature and humidity sensor restored",
    "pump_ineffective": "Pump runs without lowering water",
    "pump_ineffective_restored": "Pump drawdown recovered",
    "pump_unusual": "Unusually high pump use",
    "pump_unusual_restored": "Pump use returned below alert limits",
}


@blueprint.get("/events")
@blueprint.get("/public-events", defaults={"public": True})
def events(public=False):

    try:
        limit = int(request.args.get("limit", "100"))

        if not 1 <= limit <= 1000:
            raise ValueError

    except ValueError:
        return jsonify({
            "schema_version": 1,
            "error": {
                "code": "invalid_limit",
                "message": "Limit must be 1 through 1000"
            }
        }), 400

    if public:
        try:
            placeholders = ",".join("?" for _ in PUBLIC_EVENT_LABELS)
            with closing(connect()) as db:
                rows = db.execute(f"""
                    SELECT timestamp, event
                    FROM alarm_events
                    WHERE event IN ({placeholders})
                    ORDER BY id DESC
                    LIMIT ?
                """, (*PUBLIC_EVENT_LABELS, limit)).fetchall()
            return jsonify(
                schema_version=1, status="ok", events=[
                    {"timestamp": row["timestamp"], "event": row["event"],
                     "label": PUBLIC_EVENT_LABELS[row["event"]]}
                    for row in rows
                ]
            )
        except (sqlite3.Error, OSError):
            return jsonify(schema_version=1, status="unavailable", events=[])

    include_tests = (
        request.args.get("include_tests") == "1"
    )

    try:
        with closing(connect()) as db:

            suppressed = (
                """(
                    SELECT s.suppressed_at
                    FROM alarm_suppressed_events s
                    WHERE s.event_id=alarm_events.id
                )"""
                if suppression_available(db)
                else "NULL"
            )

            rows = db.execute(f"""
                SELECT id, timestamp, event, priority,
                       message, delivered_at, attempts,
                       {suppressed} AS suppressed_at
                FROM alarm_events
                WHERE (? OR event != 'notification_test')
                ORDER BY id DESC
                LIMIT ?
            """, (include_tests, limit)).fetchall()

            records = []

            for row in rows:
                record = dict(row)

                record["delivery_status"] = (
                    "suppressed" if row["suppressed_at"]
                    else "delivered" if row["delivered_at"]
                    else "pending"
                )

                records.append(record)

            return jsonify({
                "schema_version": 1,
                "status": "ok",
                "events": records,
                "limit": limit,
                "include_tests": include_tests
            })

    except (sqlite3.Error, OSError):
        return jsonify({
            "schema_version": 1,
            "status": "unavailable",
            "events": []
        })


@blueprint.get("/incidents")
def incident_history():
    """Read-only incident archive; active incidents first."""

    try:
        limit = int(request.args.get("limit", "100"))
        if not 1 <= limit <= 1000:
            raise ValueError
    except ValueError:
        return jsonify({
            "schema_version": 1,
            "error": {
                "code": "invalid_limit",
                "message": "Limit must be 1 through 1000",
            },
        }), 400

    try:
        with closing(connect()) as db:

            db.execute("BEGIN")

            exists = db.execute("""
                SELECT 1 FROM sqlite_master
                WHERE type='table'
                  AND name='alarm_incidents'
            """).fetchone()

            if not exists:
                return jsonify({
                    "schema_version": 1,
                    "status": "not_initialized",
                    "incidents": [],
                    "counts": None,
                })

            counts = db.execute("""
                SELECT
                    COUNT(*) AS total,
                    COUNT(CASE
                        WHEN recovered_at IS NULL
                        THEN 1 END) AS active,
                    COUNT(CASE
                        WHEN recovered_at IS NULL
                         AND acknowledged_at IS NULL
                        THEN 1 END) AS unacknowledged,
                    COUNT(CASE
                        WHEN recovered_at IS NOT NULL
                        THEN 1 END) AS recovered
                FROM alarm_incidents
            """).fetchone()

            rows = db.execute("""
                SELECT
                    i.id,
                    i.category,
                    i.started_at,
                    i.updated_at,
                    i.recovered_at,
                    i.current_severity,
                    i.highest_severity,
                    i.peak_water_height_in,
                    i.acknowledged_at,
                    i.origin,
                    (
                        SELECT COUNT(*)
                        FROM alarm_incident_events e
                        WHERE e.incident_id=i.id
                    ) AS event_count
                FROM alarm_incidents i
                ORDER BY
                    (i.recovered_at IS NOT NULL),
                    i.id DESC
                LIMIT ?
            """, (limit,)).fetchall()

            return jsonify({
                "schema_version": 1,
                "status": "ok",
                "incidents": [dict(row) for row in rows],
                "counts": dict(counts),
                "limit": limit,
            })

    except (sqlite3.Error, OSError):
        return jsonify({
            "schema_version": 1,
            "status": "unavailable",
            "incidents": [],
            "counts": None,
        })


@blueprint.get("/suppressed-events")
def suppressed_events():
    try:
        with closing(connect()) as db:
            exists = db.execute("""
                SELECT 1 FROM sqlite_master
                WHERE type='table'
                  AND name='alarm_suppressed_events'
            """).fetchone()

            if not exists:
                return jsonify({
                    "schema_version": 1,
                    "status": "not_initialized",
                    "events": [],
                })

            rows = db.execute("""
                SELECT
                    s.event_id,
                    s.incident_id,
                    s.suppressed_at,
                    s.reason,
                    e.event,
                    e.timestamp,
                    e.priority
                FROM alarm_suppressed_events s
                JOIN alarm_events e ON e.id=s.event_id
                ORDER BY s.event_id DESC
                LIMIT 100
            """).fetchall()

            return jsonify({
                "schema_version": 1,
                "status": "ok",
                "events": [dict(row) for row in rows],
            })

    except (sqlite3.Error, OSError):
        return jsonify({
            "schema_version": 1,
            "status": "unavailable",
            "events": [],
        }), 503
