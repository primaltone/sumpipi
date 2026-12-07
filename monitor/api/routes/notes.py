"""Public maintenance notes with authenticated owner changes."""

from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path
import sqlite3
from zoneinfo import ZoneInfo

from flask import Blueprint, current_app, jsonify, request

from monitor.api.security import error, require_owner


blueprint = Blueprint("notes", __name__, url_prefix="/api/v1")
EASTERN = ZoneInfo("America/New_York")
SCHEMA = """
CREATE TABLE IF NOT EXISTS notes (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    event_local TEXT NOT NULL,
    event_epoch INTEGER NOT NULL,
    title TEXT NOT NULL,
    body TEXT NOT NULL,
    revision INTEGER NOT NULL DEFAULT 1
) STRICT
"""
FIELDS = "id, event_local, title, body, revision"


def connect(*, writable=False):
    path = Path(current_app.config.get(
        "NOTES_DATABASE", Path.home() / "data/sumppi-notes.db"
    )).resolve()
    db = sqlite3.connect(path.as_uri() + ("?mode=rwc" if writable else "?mode=ro"),
                         uri=True, timeout=3)
    db.row_factory = sqlite3.Row
    return db


@blueprint.get("/notes")
def list_notes():
    try:
        with closing(connect()) as db:
            notes = db.execute(f"""
                SELECT {FIELDS} FROM notes
                ORDER BY event_epoch DESC, id DESC LIMIT 100
            """).fetchall()
    except sqlite3.OperationalError as exc:
        path = Path(current_app.config.get(
            "NOTES_DATABASE", Path.home() / "data/sumppi-notes.db"
        ))
        if path.exists() and "no such table: notes" not in str(exc):
            return error("notes_unavailable", "Notes are unavailable.", 503)
        notes = []
    except sqlite3.Error:
        return error("notes_unavailable", "Notes are unavailable.", 503)
    return jsonify(schema_version=1, notes=[dict(note) for note in notes])


def event_fields(payload):
    if set(payload) - {"event_local", "title", "body", "revision"}:
        raise ValueError("Unexpected note fields.")
    title, body, local = (payload.get(key) for key in ("title", "body", "event_local"))
    if not all(isinstance(value, str) for value in (title, body, local)):
        raise ValueError("Enter an event time, title, and note.")
    title, body = title.strip(), body.strip()
    if not 1 <= len(title) <= 100 or not 1 <= len(body) <= 1000:
        raise ValueError("Use 1 to 100 characters for the title and 1 to 1,000 for the note.")
    try:
        first = datetime.fromisoformat(local)
        canonical = first.isoformat(timespec="minutes" if len(local) == 16 else "seconds")
        if len(local) not in (16, 19) or local != canonical or first.tzinfo is not None:
            raise ValueError
        aware = first.replace(tzinfo=EASTERN)
        if aware.utcoffset() != aware.replace(fold=1).utcoffset():
            raise ValueError
        instant = aware.astimezone(timezone.utc)
        if instant.astimezone(EASTERN).replace(tzinfo=None) != first:
            raise ValueError
    except (ValueError, OverflowError):
        raise ValueError("Enter an unambiguous Eastern event date and time.") from None
    return first.isoformat(timespec="seconds"), int(instant.timestamp()), title, body


@blueprint.post("/owner/notes")
@blueprint.put("/owner/notes/<int:note_id>")
@blueprint.delete("/owner/notes/<int:note_id>")
@require_owner(public=True)
def write_note(note_id=None):
    payload = request.get_json(silent=True)
    if not isinstance(payload, dict):
        return error("invalid_note", "JSON note data is required.", 400)
    if note_id is not None and not 1 <= note_id < 2**63:
        return error("note_not_found", "Note not found.", 404)
    revision = payload.get("revision")
    if note_id is not None and (type(revision) is not int or not 1 <= revision < 2**63):
        return error("invalid_note", "A valid note revision is required.", 400)
    deleting = request.method == "DELETE"
    if deleting and set(payload) != {"revision"}:
        return error("invalid_note", "Only the note revision is required.", 400)
    if not deleting:
        try:
            fields = event_fields(payload)
        except ValueError as exc:
            return error("invalid_note", str(exc), 400)
    try:
        with closing(connect(writable=True)) as db, db:
            db.execute("BEGIN IMMEDIATE")
            db.execute(SCHEMA)
            if note_id is None:
                note_id = db.execute("""
                    INSERT INTO notes(event_local,event_epoch,title,body)
                    VALUES (?,?,?,?)
                """, fields).lastrowid
            else:
                row = db.execute("SELECT revision FROM notes WHERE id=?", (note_id,)).fetchone()
                if row is None:
                    return error("note_not_found", "Note not found.", 404)
                if row["revision"] != revision:
                    return error("note_changed", "The note has changed. Refresh before editing.", 409)
                if deleting:
                    db.execute("DELETE FROM notes WHERE id=?", (note_id,))
                else:
                    db.execute("""
                        UPDATE notes SET event_local=?, event_epoch=?, title=?, body=?,
                                         revision=revision+1 WHERE id=?
                    """, (*fields, note_id))
    except sqlite3.Error:
        return error("notes_unavailable", "Notes are unavailable.", 503)
    return jsonify(schema_version=1, id=note_id), 201 if request.method == "POST" else 200
