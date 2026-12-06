"""SumpPi owner authentication and authorization."""

import functools
import hmac
import json
import os
import secrets
import sqlite3
import time

from contextlib import closing
from datetime import timedelta
from pathlib import Path

from flask import (
    Blueprint, current_app, jsonify,
    request, session
)

from werkzeug.security import check_password_hash


blueprint = Blueprint(
    "security", __name__,
    url_prefix="/api/v1/auth"
)

SESSION_HOURS = 8
LOGIN_WINDOW_SECONDS = 900
MAX_FAILED_LOGINS = 5

CONFIG_PATH = (
    Path.home() / ".config/sumppi/owner-auth.json"
)

DATABASE_PATH = (
    Path.home() / "data/sumppi-auth.db"
)


def error(code, message, status):
    return jsonify({
        "schema_version": 1,
        "error": {
            "code": code,
            "message": message,
        },
    }), status


def initialize_database(path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)

    with closing(sqlite3.connect(path)) as db:
        with db:
            db.execute("""
                CREATE TABLE IF NOT EXISTS login_failures (
                    id INTEGER PRIMARY KEY,
                    attempted_at REAL NOT NULL
                )
            """)

    with closing(sqlite3.connect(path)) as db:
        with db:
            db.execute("""
                CREATE TABLE IF NOT EXISTS owner_sessions (
                    token TEXT PRIMARY KEY,
                    expires_at REAL NOT NULL
                )
            """)

    os.chmod(path, 0o600)


def install(app, config_path=CONFIG_PATH,
            database_path=DATABASE_PATH):

    app.config.update(
        OWNER_AUTH_ENABLED=False,
        OWNER_PASSWORD_HASH=None,
        OWNER_ORIGIN=None,
        OWNER_AUTH_DATABASE=str(database_path),
        SESSION_COOKIE_NAME="sumppi_owner",
        SESSION_COOKIE_SECURE=True,
        SESSION_COOKIE_HTTPONLY=True,
        SESSION_COOKIE_SAMESITE="Strict",
        SESSION_COOKIE_PATH="/api/v1/",
        PERMANENT_SESSION_LIFETIME=timedelta(
            hours=SESSION_HOURS
        ),
        SESSION_REFRESH_EACH_REQUEST=False,
    )

    config_path = Path(config_path)

    if config_path.exists():
        try:
            if config_path.stat().st_mode & 0o077:
                raise ValueError(
                    "Authentication configuration permissions"
                )

            config = json.loads(config_path.read_text())

            password_hash = config["password_hash"]
            secret_key = config["secret_key"]
            origin = config["origin"]

            if not password_hash.startswith("scrypt:"):
                raise ValueError("Unsupported password hash")

            if len(secret_key) < 64:
                raise ValueError("Insufficient signing secret")

            if not origin.startswith("https://"):
                raise ValueError("HTTPS origin required")

            if "/" in origin[len("https://"):]:
                raise ValueError("Invalid owner origin")

            initialize_database(database_path)

            app.config.update(
                SECRET_KEY=secret_key,
                OWNER_PASSWORD_HASH=password_hash,
                OWNER_ORIGIN=origin,
                OWNER_AUTH_ENABLED=True,
            )

        except (OSError, ValueError, KeyError,
                TypeError, AttributeError, sqlite3.Error):
            app.logger.error(
                "Owner authentication configuration invalid; "
                "owner access disabled."
            )

    app.register_blueprint(blueprint)

    @app.after_request
    def protect_auth_response(response):
        if request.path.startswith((
            "/api/v1/auth/",
            "/api/v1/owner/",
        )):
            response.headers["Cache-Control"] = "no-store"
        return response


def owner_transport():
    return (
        current_app.config["OWNER_AUTH_ENABLED"]
        and request.is_secure
        and request.host_url.rstrip("/")
            == current_app.config["OWNER_ORIGIN"]
    )


def create_owner_session():
    token = secrets.token_urlsafe(32)
    expires = time.time() + SESSION_HOURS * 3600

    with closing(sqlite3.connect(
        current_app.config["OWNER_AUTH_DATABASE"],
        timeout=5,
    )) as db:
        with db:
            db.execute("""
                DELETE FROM owner_sessions
                WHERE expires_at <= ?
            """, (time.time(),))

            db.execute("""
                INSERT INTO owner_sessions(token, expires_at)
                VALUES (?, ?)
            """, (token, expires))

    return token, expires


def revoke_owner_session(token):
    if not isinstance(token, str):
        return

    with closing(sqlite3.connect(
        current_app.config["OWNER_AUTH_DATABASE"],
        timeout=5,
    )) as db:
        with db:
            db.execute("""
                DELETE FROM owner_sessions
                WHERE token=?
            """, (token,))


def owner_session_exists(token):
    if not isinstance(token, str):
        return False

    try:
        with closing(sqlite3.connect(
            current_app.config["OWNER_AUTH_DATABASE"],
            timeout=2,
        )) as db:
            return db.execute("""
                SELECT 1 FROM owner_sessions
                WHERE token=? AND expires_at>?
            """, (token, time.time())).fetchone() is not None

    except (sqlite3.Error, OSError):
        return False


def is_owner():
    if not owner_transport():
        return False

    expires = session.get("owner_expires", 0)

    return (
        session.get("role") == "owner"
        and isinstance(expires, (int, float))
        and expires > time.time()
        and owner_session_exists(
            session.get("owner_session")
        )
    )


def valid_origin():
    return (
        request.headers.get("Origin")
        == current_app.config["OWNER_ORIGIN"]
    )


def valid_csrf():
    expected = session.get("csrf_token")
    supplied = request.headers.get("X-CSRF-Token")

    return (
        isinstance(expected, str)
        and isinstance(supplied, str)
        and hmac.compare_digest(
            expected.encode("utf-8"),
            supplied.encode("utf-8"),
        )
    )


def require_owner(function):
    """Protect every owner-only API operation."""

    @functools.wraps(function)
    def wrapped(*args, **kwargs):
        if not is_owner():
            return error(
                "owner_required",
                "Owner authentication required.",
                401,
            )

        if request.method not in ("GET", "HEAD"):
            if not valid_origin() or not valid_csrf():
                return error(
                    "csrf_rejected",
                    "Request authorization rejected.",
                    403,
                )

        return function(*args, **kwargs)

    return wrapped


def verify_login(password):
    """Serialize login attempts across Gunicorn workers."""

    path = current_app.config["OWNER_AUTH_DATABASE"]
    now = time.time()

    with closing(sqlite3.connect(
        path, timeout=5
    )) as db:

        with db:
            db.execute("BEGIN IMMEDIATE")

            db.execute("""
                DELETE FROM login_failures
                WHERE attempted_at <= ?
            """, (now - LOGIN_WINDOW_SECONDS,))

            count = db.execute("""
                SELECT COUNT(*) FROM login_failures
            """).fetchone()[0]

            if count >= MAX_FAILED_LOGINS:
                return "limited"

            if check_password_hash(
                current_app.config["OWNER_PASSWORD_HASH"],
                password,
            ):
                db.execute("DELETE FROM login_failures")
                return "accepted"

            db.execute("""
                INSERT INTO login_failures(attempted_at)
                VALUES (?)
            """, (now,))

            return "rejected"


@blueprint.get("/status")
def status():
    owner = is_owner()

    return jsonify({
        "schema_version": 1,
        "role": "owner" if owner else "guest",
        "login_available": owner_transport(),
        "csrf_token": (
            session.get("csrf_token") if owner else None
        ),
        "permissions": {
            "view_dashboard": True,
            "acknowledge_incidents": owner,
            "silence_reminders": owner,
            "add_incident_notes": owner,
            "change_operational_settings": False,
            "configure_status_report": owner,
        },
    })


@blueprint.post("/login")
def login():
    if not owner_transport():
        return error(
            "login_unavailable",
            "Owner login is unavailable on this connection.",
            403,
        )

    if not valid_origin():
        return error(
            "origin_rejected",
            "Request origin rejected.",
            403,
        )

    if not request.is_json:
        return error(
            "invalid_content_type",
            "JSON request required.",
            415,
        )

    payload = request.get_json(silent=True)

    if not isinstance(payload, dict):
        return error(
            "invalid_request", "Invalid request.", 400
        )

    password = payload.get("password")

    if (
        not isinstance(password, str)
        or not 1 <= len(password) <= 256
    ):
        return error(
            "invalid_credentials",
            "Invalid credentials.",
            401,
        )

    try:
        result = verify_login(password)
    except (sqlite3.Error, ValueError, OSError):
        return error(
            "authentication_unavailable",
            "Authentication temporarily unavailable.",
            503,
        )

    if result == "limited":
        response, status_code = error(
            "login_rate_limited",
            "Too many failed login attempts.",
            429,
        )

        response.headers["Retry-After"] = str(
            LOGIN_WINDOW_SECONDS
        )

        return response, status_code

    if result != "accepted":
        return error(
            "invalid_credentials",
            "Invalid credentials.",
            401,
        )

    try:
        revoke_owner_session(session.get("owner_session"))
        token, expires = create_owner_session()
    except (sqlite3.Error, OSError):
        return error(
            "authentication_unavailable",
            "Authentication temporarily unavailable.",
            503,
        )

    session.clear()
    session.permanent = True

    session["role"] = "owner"
    session["owner_session"] = token
    session["owner_expires"] = expires
    session["csrf_token"] = secrets.token_urlsafe(32)

    return jsonify({
        "schema_version": 1,
        "status": "authenticated",
        "role": "owner",
        "csrf_token": session["csrf_token"],
    })


@blueprint.post("/logout")
@require_owner
def logout():
    try:
        revoke_owner_session(session.get("owner_session"))
    except (sqlite3.Error, OSError):
        return error(
            "logout_unavailable",
            "Logout temporarily unavailable.",
            503,
        )

    session.clear()

    return jsonify({
        "schema_version": 1,
        "status": "logged_out",
        "role": "guest",
    })
