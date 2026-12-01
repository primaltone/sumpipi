"""Acquire and ingest rolling NOAA daily observations."""

import csv
import fcntl
import hashlib
import io
import json
import sqlite3
import urllib.parse
import urllib.request

from datetime import date, datetime, timedelta, timezone
from pathlib import Path
from zoneinfo import ZoneInfo

from monitor.weather import import_daily
from monitor.weather.daily_health import update_health
from monitor.weather.forecast import atomic_write

STATION = "USW00093820"
WINDOW_DAYS = 30
MAX_BYTES = 1024 * 1024
TIMEOUT = 60

TIMEZONE = ZoneInfo("America/New_York")

API = (
    "https://www.ncei.noaa.gov/access/services/data/v1"
)

JOURNAL = (
    Path.home() / "logs/weather/daily.jsonl"
)

STATE = Path.home() / "weather/state/daily.json"
LOCK = Path.home() / "weather/state/daily.lock"

REQUIRED = {
    "STATION", "DATE",
    "PRCP", "TMIN", "TMAX", "SNOW", "SNWD",
    "PRCP_ATTRIBUTES", "TMIN_ATTRIBUTES",
    "TMAX_ATTRIBUTES", "SNOW_ATTRIBUTES",
    "SNWD_ATTRIBUTES",
}


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def request_window(today):
    return (
        today - timedelta(days=WINDOW_DAYS),
        today - timedelta(days=1),
    )


def download(start, end):
    params = {
        "dataset": "daily-summaries",
        "stations": STATION,
        "startDate": start.isoformat(),
        "endDate": end.isoformat(),
        "dataTypes": "PRCP,TMIN,TMAX,SNOW,SNWD",
        "units": "standard",
        "includeAttributes": "true",
        "includeStationName": "true",
        "format": "csv",
    }

    request = urllib.request.Request(
        API + "?" + urllib.parse.urlencode(params),
        headers={
            "User-Agent": "SumpPi/0.1 weather monitoring",
            "Accept": "text/csv",
        },
    )

    with urllib.request.urlopen(
        request, timeout=TIMEOUT
    ) as response:
        raw = response.read(MAX_BYTES + 1)

    if len(raw) > MAX_BYTES:
        raise ValueError("NOAA response exceeds size limit")

    return raw


def validate(raw, start, end):
    if len(raw) > MAX_BYTES:
        raise ValueError("NOAA response exceeds size limit")

    reader = csv.DictReader(
        io.StringIO(raw.decode("utf-8-sig"))
    )

    if not REQUIRED.issubset(reader.fieldnames or []):
        raise ValueError("Required CSV columns missing")

    dates = set()

    for row in reader:
        if row["STATION"] != STATION:
            raise ValueError("Unexpected station")

        day = date.fromisoformat(row["DATE"])

        if not start <= day <= end:
            raise ValueError("Observation outside request")

        if day in dates:
            raise ValueError("Duplicate observation date")

        # Reuse the existing measurement parser.
        import_daily.parse_row(row)

        dates.add(day)

    if not dates:
        raise ValueError("No daily observations returned")

    expected = {
        start + timedelta(days=offset)
        for offset in range((end - start).days + 1)
    }

    return {
        "records": len(dates),
        "first_date": min(dates).isoformat(),
        "latest_date": max(dates).isoformat(),
        "missing_dates": [
            day.isoformat()
            for day in sorted(expected - dates)
        ],
        "coverage_percent": round(
            100 * len(dates) / len(expected), 3
        ),
        "unpublished_completed_days": (
            end - max(dates)
        ).days,
    }


def archive(raw, today):
    digest = hashlib.sha256(raw).hexdigest()

    target = (
        import_daily.ROOT
        / "noaa-daily"
        / f"rolling-{today:%Y%m%d}-{digest}.csv"
    )

    target.parent.mkdir(parents=True, exist_ok=True)

    duplicate = target.exists()

    if duplicate:
        if target.read_bytes() != raw:
            raise ValueError("Archive checksum mismatch")
    else:
        atomic_write(target, raw)

    return target, digest, duplicate


def ingest(path):
    db = sqlite3.connect(
        import_daily.DATABASE.resolve().as_uri()
        + "?mode=rw",
        uri=True,
    )

    try:
        db.execute("PRAGMA foreign_keys=ON")
        db.execute("PRAGMA busy_timeout=10000")

        if db.execute(
            "PRAGMA user_version"
        ).fetchone()[0] != 1:
            raise RuntimeError("Unexpected schema version")

        before = db.execute(
            "SELECT COUNT(*) FROM daily_observations"
        ).fetchone()[0]

        import_daily.import_file(db, path)

        after = db.execute(
            "SELECT COUNT(*) FROM daily_observations"
        ).fetchone()[0]

        latest = db.execute("""
            SELECT MAX(observation_date)
            FROM v_weather_daily
        """).fetchone()[0]

        return {
            "inserted_revisions": after - before,
            "database_latest_date": latest,
        }

    finally:
        db.close()


def acquire(today=None):
    if today is None:
        today = datetime.now(TIMEZONE).date()

    start, end = request_window(today)

    raw = download(start, end)
    retrieved_at = utc_now()

    coverage = validate(raw, start, end)

    path, digest, duplicate = archive(raw, today)

    result = ingest(path)

    return {
        "retrieved_at": retrieved_at,
        "completed_at": utc_now(),
        "status": "ok",
        "station": STATION,
        "request_start": start.isoformat(),
        "request_end": end.isoformat(),
        "archive": str(
            path.relative_to(import_daily.ROOT)
        ),
        "sha256": digest,
        "duplicate_archive": duplicate,
        "raw_bytes": len(raw),
        **coverage,
        **result,
    }


def journal(event):
    import os

    JOURNAL.parent.mkdir(parents=True, exist_ok=True)

    with JOURNAL.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(event) + "\n")
        stream.flush()
        os.fsync(stream.fileno())


def load_state():
    if not STATE.exists():
        return {
            "consecutive_failures": 0,
            "outage_reported": False,
        }

    return json.loads(STATE.read_text())


def save_state(state):
    STATE.parent.mkdir(parents=True, exist_ok=True)

    atomic_write(
        STATE,
        (json.dumps(state, indent=2) + chr(10)).encode(),
    )


def run_acquisition():
    state = load_state()
    previous = state.get("consecutive_failures", 0)

    try:
        event = acquire()

    except Exception as exc:
        event = {
            "completed_at": utc_now(),
            "status": "error",
            "error": str(exc),
        }

        state["consecutive_failures"] = previous + 1
        state["last_failure"] = event
        result = 1

    else:
        state["consecutive_failures"] = 0

        if previous:
            event["recovered_after_failures"] = previous

        state["last_success"] = event
        result = 0

    event["consecutive_failures"] = (
        state["consecutive_failures"]
    )

    save_state(state)

    event["notification"] = update_health(state)

    save_state(state)
    journal(event)

    print(json.dumps(event, indent=2))

    return result


def main():
    LOCK.parent.mkdir(parents=True, exist_ok=True)

    with LOCK.open("a") as lock:
        try:
            fcntl.flock(
                lock,
                fcntl.LOCK_EX | fcntl.LOCK_NB,
            )

        except BlockingIOError:
            print("Daily acquisition already running")
            return 75

        return run_acquisition()


if __name__ == "__main__":
    raise SystemExit(main())
