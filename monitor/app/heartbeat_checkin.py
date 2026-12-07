"""Send an independent Healthchecks.io signal when the alarm worker is healthy."""

from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path
import json
import re
import sqlite3
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener


INTERVAL_SECONDS = 60
MAX_ALARM_AGE_SECONDS = 20
DEFAULT_DATABASE = Path.home() / "data/sumppi-alarms.db"
PING_URL = re.compile(
    r"https://hc-ping\.com/[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}"
)
SCHEMA = """
CREATE TABLE IF NOT EXISTS heartbeat_checkin (
    id INTEGER PRIMARY KEY CHECK(id = 1),
    revision INTEGER NOT NULL,
    enabled INTEGER NOT NULL,
    ping_url TEXT,
    last_outcome TEXT,
    last_attempt TEXT,
    last_success TEXT
) STRICT
"""


def connect(path, *, writable=False):
    mode = "rw" if writable else "ro"
    return sqlite3.connect(Path(path).resolve().as_uri() + f"?mode={mode}", uri=True, timeout=3)


def read(db):
    if not db.execute("""
        SELECT 1 FROM sqlite_master WHERE type='table' AND name='heartbeat_checkin'
    """).fetchone():
        return 0, False, None, None, None, None
    row = db.execute("""
        SELECT revision, enabled, ping_url, last_outcome, last_attempt, last_success
        FROM heartbeat_checkin WHERE id=1
    """).fetchone()
    if row is None:
        return 0, False, None, None, None, None
    return row


def public_settings(db):
    revision, enabled, url, outcome, attempt, success = read(db)
    return {
        "revision": revision, "enabled": bool(enabled), "configured": url is not None,
        "interval_seconds": INTERVAL_SECONDS, "last_outcome": outcome,
        "last_attempt": attempt, "last_success": success,
    }


class RevisionConflict(Exception):
    pass


def update(db, payload):
    if not isinstance(payload, dict) or set(payload) != {"revision", "enabled", "ping_url"}:
        raise ValueError("Provide a revision, enable switch, and check-in URL.")
    revision, enabled, supplied = (payload[key] for key in ("revision", "enabled", "ping_url"))
    if type(revision) is not int or revision < 0 or type(enabled) is not bool:
        raise ValueError("Invalid heartbeat settings.")
    if supplied is not None:
        if not isinstance(supplied, str):
            raise ValueError("Enter a Healthchecks.io UUID check-in URL.")
        supplied = supplied.strip()
        if supplied and not PING_URL.fullmatch(supplied):
            raise ValueError("Enter the HTTPS UUID check-in URL from Healthchecks.io.")
    db.execute("BEGIN IMMEDIATE")
    previous, was_enabled, saved_url, *_ = read(db)
    if revision != previous:
        raise RevisionConflict
    url = saved_url if supplied is None else supplied or None
    if enabled and url is None:
        raise ValueError("Add a Healthchecks.io check-in URL before enabling.")
    if bool(was_enabled) != enabled or url != saved_url:
        db.execute(SCHEMA)
        db.execute("""
          INSERT INTO heartbeat_checkin(id,revision,enabled,ping_url) VALUES (1,?,?,?)
          ON CONFLICT(id) DO UPDATE SET revision=excluded.revision, enabled=excluded.enabled,
            ping_url=excluded.ping_url, last_outcome=NULL, last_attempt=NULL,
            last_success=CASE WHEN heartbeat_checkin.ping_url=excluded.ping_url
                              THEN heartbeat_checkin.last_success ELSE NULL END
        """, (previous + 1, int(enabled), url))
    return public_settings(db)


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def send(url):
    opener = build_opener(ProxyHandler({}), NoRedirect())
    request = Request(url, data=b"", method="POST")
    with opener.open(request, timeout=8) as response:
        return response.status == 200 and response.read(32).strip() == b"OK"


def fresh_alarm(db, now):
    row = db.execute("SELECT updated_at, state_json FROM alarm_state WHERE id=1").fetchone()
    if row is None:
        return False
    try:
        age = (now - datetime.fromisoformat(row[0])).total_seconds()
        state = json.loads(row[1])
        return (-5 <= age <= MAX_ALARM_AGE_SECONDS
                and isinstance(state, dict)
                and state.get("sensor_status") not in (None, "starting", "stopped"))
    except (ValueError, TypeError, OverflowError):
        return False


def run_once(path=DEFAULT_DATABASE, *, sender=send, clock=lambda: datetime.now(timezone.utc)):
    with closing(connect(path)) as db:
        revision, enabled, url, *_ = read(db)
        if not enabled:
            return "disabled"
        fresh = fresh_alarm(db, clock())
    if not url or not PING_URL.fullmatch(url):
        outcome = "invalid_configuration"
    elif not fresh:
        outcome = "alarm_heartbeat_stale"
    else:
        try:
            outcome = "accepted" if sender(url) else "delivery_failed"
        except (OSError, ValueError):
            outcome = "delivery_failed"
    at = clock().isoformat()
    with closing(connect(path, writable=True)) as db, db:
        db.execute("""
          UPDATE heartbeat_checkin SET last_outcome=?, last_attempt=?,
            last_success=CASE WHEN ?='accepted' THEN ? ELSE last_success END
          WHERE id=1 AND revision=?
        """, (outcome, at, outcome, at, revision))
    return outcome


if __name__ == "__main__":
    try:
        result = run_once()
    except sqlite3.Error:
        raise SystemExit("Heartbeat storage unavailable.") from None
    if result not in ("disabled", "accepted"):
        print(f"Healthchecks.io check-in: {result.replace('_', ' ')}.", flush=True)
