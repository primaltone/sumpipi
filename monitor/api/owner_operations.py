"""Authenticated incident operations.

These operations do not modify alarm detector state.
"""

import sqlite3

from contextlib import closing
from pathlib import Path

from flask import (
    Blueprint, current_app, jsonify, request
)

from monitor.app import incidents
from monitor.api.security import require_owner, error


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
@require_owner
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
@require_owner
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
@require_owner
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
