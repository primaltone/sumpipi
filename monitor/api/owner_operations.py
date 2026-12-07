"""Authenticated incident operations.

These operations do not modify alarm detector state.
"""

import json
import sqlite3

from contextlib import closing
from pathlib import Path

from flask import (
    Blueprint, current_app, jsonify, request
)

from monitor.app import alarm_settings, heartbeat_checkin, incidents, owner_notices, status_schedule
from monitor.app.alarm_engine import load_config
from monitor.api.security import require_owner, error, owner_mode


blueprint = Blueprint(
    "owner_operations",
    __name__,
    url_prefix="/api/v1/owner",
)


def connect():
    path = Path(current_app.config.get(
        "ALARM_DATABASE",
        Path.home() / "data/sumppi-alarms.db",
    )).resolve()

    db = sqlite3.connect(
        path.as_uri() + "?mode=rw",
        uri=True,
        timeout=3,
    )

    db.row_factory = sqlite3.Row
    db.execute("PRAGMA foreign_keys=ON")
    db.execute("PRAGMA busy_timeout=3000")

    return db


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


@blueprint.post("/incidents/<int:incident_id>/acknowledge")
@require_owner(public=True)
def acknowledge(incident_id):
    try:
        with closing(connect()) as db:
            with db:
                db.execute("BEGIN IMMEDIATE")

                row = db.execute("""
                    SELECT id, recovered_at, acknowledged_at
                    FROM alarm_incidents
                    WHERE id=?
                """, (incident_id,)).fetchone()

                if row is None:
                    return error(
                        "incident_not_found",
                        "Incident not found.", 404
                    )

                if row["recovered_at"] is not None:
                    return error(
                        "incident_recovered",
                        "Incident has already recovered.", 409
                    )

                changed = incidents.acknowledge(
                    db, incident_id, "owner"
                )

                if changed:
                    audit(db, incident_id, "acknowledge")

        return jsonify({
            "schema_version": 1,
            "status": "ok",
            "changed": changed,
            "incident_id": incident_id,
        })

    except (sqlite3.Error, OSError):
        return error(
            "incident_storage_unavailable",
            "Incident storage unavailable.", 503
        )


@blueprint.post("/incidents/<int:incident_id>/notes")
@require_owner(public=True)
def add_note(incident_id):
    if not request.is_json:
        return error(
            "invalid_content_type",
            "JSON request required.", 415
        )

    payload = request.get_json(silent=True)

    if not isinstance(payload, dict):
        return error(
            "invalid_request", "Invalid request.", 400
        )

    note = payload.get("note")

    if (
        not isinstance(note, str)
        or not note.strip()
        or len(note.strip()) > 2000
    ):
        return error(
            "invalid_note",
            "Note must contain 1-2000 characters.",
            400
        )

    try:
        with closing(connect()) as db:
            with db:
                db.execute("BEGIN IMMEDIATE")

                if db.execute("""
                    SELECT 1 FROM alarm_incidents
                    WHERE id=?
                """, (incident_id,)).fetchone() is None:
                    return error(
                        "incident_not_found",
                        "Incident not found.", 404
                    )

                note_id = incidents.add_note(
                    db, incident_id, "owner", note
                )

                audit(db, incident_id, "add_note")

        return jsonify({
            "schema_version": 1,
            "status": "ok",
            "incident_id": incident_id,
            "note_id": note_id,
        }), 201

    except (sqlite3.Error, OSError):
        return error(
            "incident_storage_unavailable",
            "Incident storage unavailable.", 503
        )


@blueprint.get("/incidents/<int:incident_id>/notes")
@require_owner(public=True)
def get_notes(incident_id):
    try:
        with closing(connect()) as db:
            db.execute("PRAGMA query_only=ON")

            if db.execute("""
                SELECT 1 FROM alarm_incidents
                WHERE id=?
            """, (incident_id,)).fetchone() is None:
                return error(
                    "incident_not_found",
                    "Incident not found.", 404
                )

            rows = db.execute("""
                SELECT id, created_at, author, note
                FROM alarm_incident_notes
                WHERE incident_id=?
                ORDER BY id DESC
                LIMIT 100
            """, (incident_id,)).fetchall()

        response = jsonify({
            "schema_version": 1,
            "status": "ok",
            "notes": [dict(row) for row in rows],
        })

        response.headers["Cache-Control"] = "no-store"
        return response

    except (sqlite3.Error, OSError):
        return error(
            "incident_storage_unavailable",
            "Incident storage unavailable.", 503
        )


from monitor.app import reminder_silence


@blueprint.post("/incidents/<int:incident_id>/silence")
@require_owner(public=True)
def silence(incident_id):
    payload = request.get_json(silent=True)

    if not isinstance(payload, dict):
        return error(
            "invalid_request", "JSON request required.", 400
        )

    minutes = payload.get("minutes")

    try:
        with closing(connect()) as db:
            with db:
                db.execute("BEGIN IMMEDIATE")

                expires = reminder_silence.start(
                    db, incident_id, minutes
                )

        return jsonify({
            "schema_version": 1,
            "status": "ok",
            "incident_id": incident_id,
            "expires_at_epoch": expires,
        })

    except LookupError:
        return error(
            "incident_not_found", "Incident not found.", 404
        )

    except ValueError as exc:
        return error("silence_rejected", str(exc), 400)

    except (sqlite3.Error, OSError):
        return error(
            "incident_storage_unavailable",
            "Incident storage unavailable.", 503
        )


@blueprint.post("/incidents/<int:incident_id>/resume")
@require_owner(public=True)
def resume(incident_id):
    try:
        with closing(connect()) as db:
            with db:
                db.execute("BEGIN IMMEDIATE")

                changed = reminder_silence.cancel(
                    db, incident_id
                )

        return jsonify({
            "schema_version": 1,
            "status": "ok",
            "changed": changed,
        })

    except (sqlite3.Error, OSError):
        return error(
            "incident_storage_unavailable",
            "Incident storage unavailable.", 503
        )


@blueprint.get("/incidents/<int:incident_id>/silence")
@require_owner(public=True)
def silence_status(incident_id):
    import time

    try:
        with closing(connect()) as db:
            row = db.execute("""
                SELECT s.expires_at
                FROM alarm_incident_silences s
                JOIN alarm_incidents i
                  ON i.id=s.incident_id
                WHERE s.incident_id=?
                  AND s.started_at <= ?
                  AND s.expires_at > ?
                  AND i.recovered_at IS NULL
                  AND i.current_severity='high'
            """, (
                incident_id, time.time(), time.time()
            )).fetchone()

        return jsonify({
            "schema_version": 1,
            "status": "ok",
            "expires_at_epoch": (
                row["expires_at"] if row else None
            ),
        })

    except (sqlite3.Error, OSError):
        return error(
            "incident_storage_unavailable",
            "Incident storage unavailable.", 503
        )


def write_schedule(db, previous, settings):
    db.execute("""
        CREATE TABLE IF NOT EXISTS status_report_settings_history (
            revision INTEGER PRIMARY KEY,
            updated_at TEXT NOT NULL,
            actor TEXT NOT NULL,
            settings_json TEXT NOT NULL
        )
    """)
    revision = db.execute("""
        INSERT INTO status_report_settings_history
        (updated_at, actor, settings_json) VALUES (?, ?, ?)
    """, (
        incidents.timestamp(), "owner",
        json.dumps(settings, sort_keys=True),
    )).lastrowid
    owner_notices.settings_change(db, previous, settings, owner_mode())
    return revision


@blueprint.put("/alarm-settings")
@require_owner(public=True)
def update_alarm_settings():
    payload = request.get_json(silent=True)
    try:
        if not isinstance(payload, dict) or payload.keys() != {
            "alarm_revision", "alarms", "report_revision", "report",
        }:
            raise ValueError("Provide alarm and status report settings and their revisions.")
        for name in ("alarm_revision", "report_revision"):
            if type(payload[name]) is not int or payload[name] < 0:
                raise ValueError("Invalid settings revision.")
        base = load_config()
        alarm_settings.validate(payload["alarms"], base)
        status_schedule.validate(payload["report"])
        report = {**status_schedule.DEFAULT, **payload["report"]}
    except ValueError as exc:
        return error("invalid_alarm_settings", str(exc), 400)
    except OSError:
        return error("alarm_settings_unavailable", "Alarm settings unavailable.", 503)

    try:
        with closing(connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            alarm_revision, previous_alarms = alarm_settings.read(db, base)
            report_revision, previous_report, _ = status_schedule.read_settings(db)
            if (alarm_revision, report_revision) != (
                payload["alarm_revision"], payload["report_revision"],
            ):
                return error("alarm_settings_conflict", "Settings changed. Reload before saving.", 409)

            alarms = {**previous_alarms, **payload["alarms"]}
            if alarms != previous_alarms:
                alarm_revision = alarm_settings.write(db, alarms, incidents.timestamp())
                details = [
                    f"{key}: {previous_alarms[key]} → {value}"
                    for key, value in alarms.items() if previous_alarms[key] != value
                ]
                owner_notices.enqueue(db, "\n".join([
                    f"Owner changed alarm settings from the {owner_mode()} dashboard.",
                    *details,
                ]))
            if report != previous_report:
                report_revision = write_schedule(db, previous_report, report)
            return jsonify({
                "schema_version": 1, "alarm_revision": alarm_revision,
                "alarms": alarms, "report_revision": report_revision, "report": report,
            })
    except (sqlite3.Error, OSError, ValueError):
        return error("alarm_settings_unavailable", "Alarm settings unavailable.", 503)


@blueprint.route("/heartbeat", methods=["GET", "PUT"])
@require_owner(public=True)
def heartbeat():
    try:
        with closing(connect()) as db, db:
            if request.method == "PUT":
                settings = heartbeat_checkin.update(db, request.get_json(silent=True))
            else:
                settings = heartbeat_checkin.public_settings(db)
            return jsonify(schema_version=1, **settings)
    except heartbeat_checkin.RevisionConflict:
        return error("heartbeat_conflict", "Heartbeat settings changed. Reload before saving.", 409)
    except ValueError as exc:
        return error("invalid_heartbeat", str(exc), 400)
    except (sqlite3.Error, OSError):
        return error("heartbeat_unavailable", "Heartbeat settings unavailable.", 503)


@blueprint.route("/status-report", methods=["GET", "PUT"])
@require_owner(public=True)
def status_report():
    if request.method == "PUT":
        payload = request.get_json(silent=True)
        try:
            if not isinstance(payload, dict) or payload.keys() != {"revision", "settings"}:
                raise ValueError("Provide a settings revision and schedule.")
            if type(payload["revision"]) is not int or payload["revision"] < 0:
                raise ValueError("Invalid settings revision.")
            status_schedule.validate(payload["settings"])
            payload["settings"] = {**status_schedule.DEFAULT, **payload["settings"]}
        except ValueError as exc:
            return error("invalid_status_schedule", str(exc), 400)

    try:
        with closing(connect()) as db, db:
            if request.method == "PUT":
                db.execute("BEGIN IMMEDIATE")

            revision, settings, _ = status_schedule.read_settings(db)

            if request.method == "PUT":
                if revision != payload["revision"]:
                    return error(
                        "status_schedule_conflict",
                        "Settings changed. Reopen the report and try again.", 409,
                    )
                if settings != payload["settings"]:
                    previous = settings
                    settings = payload["settings"]
                    revision = write_schedule(db, previous, settings)

            latest_delivery = None
            if db.execute("""
                SELECT 1 FROM sqlite_master
                WHERE type='table' AND name='status_report_deliveries'
            """).fetchone():
                delivery = db.execute("""
                    SELECT occurrence_epoch, outcome, sent_at
                    FROM status_report_deliveries ORDER BY occurrence_epoch DESC LIMIT 1
                """).fetchone()
                if delivery is not None:
                    latest_delivery = dict(delivery)

            return jsonify({
                "schema_version": 1,
                "latest_delivery": latest_delivery,
                "revision": revision,
                "settings": settings,
                "delivery_enabled": settings["enabled"],
                **status_schedule.owner_report_period(db, settings),
            })

    except (sqlite3.Error, OSError, ValueError):
        return error(
            "status_schedule_unavailable", "Status report settings unavailable.", 503,
        )
