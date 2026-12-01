"""Acquire and archive NWS quantitative weather forecasts."""

import gzip
import math
from monitor.weather.health import update_health
from monitor.weather.intervals import (
    parse_interval,
    analyze_coverage,
)
import hashlib
import json
import os
import tempfile

from datetime import datetime, timezone
from pathlib import Path
from urllib.request import Request, urlopen

ROOT = Path.home() / "weather"
ARCHIVE = ROOT / "raw/nws-forecasts/archive"
STATE = ROOT / "state/forecast.json"
GRID = ROOT / "raw/nws-forecasts/grid-point.json"
JOURNAL = Path.home() / "logs/weather/forecast.jsonl"

MAX_BYTES = 5 * 1024 * 1024
TIMEOUT = 60
MAX_FORECAST_AGE_HOURS = 12


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def atomic_write(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)

    fd, name = tempfile.mkstemp(
        prefix=f".{path.name}.",
        dir=path.parent,
    )

    try:
        with os.fdopen(fd, "wb") as f:
            f.write(content)
            f.flush()
            os.fsync(f.fileno())

        os.replace(name, path)

    finally:
        Path(name).unlink(missing_ok=True)


def save_state(state):
    atomic_write(
        STATE,
        json.dumps(state, indent=2).encode(),
    )


def load_state():
    if not STATE.exists():
        return {"consecutive_failures": 0}

    return json.loads(STATE.read_text())


def journal(event):
    JOURNAL.parent.mkdir(parents=True, exist_ok=True)

    with JOURNAL.open("a") as f:
        f.write(json.dumps(event) + "\n")
        f.flush()
        os.fsync(f.fileno())


def validate(data):
    p = data["properties"]

    issued = datetime.fromisoformat(p["updateTime"])

    if issued.tzinfo is None:
        raise ValueError("Forecast timestamp lacks timezone")

    age_hours = (
        datetime.now(timezone.utc) - issued
    ).total_seconds() / 3600

    if age_hours < -0.083333:
        raise ValueError("Forecast issuance is in the future")

    if age_hours > MAX_FORECAST_AGE_HOURS:
        raise ValueError(
            f"Stale forecast: {age_hours:.1f} hours old"
        )

    qpf = p["quantitativePrecipitation"]

    if qpf["uom"] != "wmoUnit:mm":
        raise ValueError("Unexpected precipitation units")

    if not qpf["values"]:
        raise ValueError("Empty precipitation forecast")

    for entry in qpf["values"]:
        if "validTime" not in entry:
            raise ValueError("Missing forecast interval")

        value = entry["value"]

        if value is not None:
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value < 0
            ):
                raise ValueError("Invalid precipitation value")

    parse_interval(p["validTimes"])

    coverage = analyze_coverage(qpf["values"])

    if coverage["known_hours"] == 0:
        raise ValueError("All precipitation values missing")

    return p


def archive(raw, properties):
    digest = hashlib.sha256(raw).hexdigest()

    issued = datetime.fromisoformat(
        properties["updateTime"]
    ).astimezone(timezone.utc)

    directory = ARCHIVE / issued.strftime("%Y/%m")

    name = (
        f"{properties['gridId']}-"
        f"{properties['gridX']}-"
        f"{properties['gridY']}-"
        f"{issued.strftime('%Y%m%dT%H%M%SZ')}-"
        f"{digest}.json.gz"
    )

    target = directory / name
    duplicate = target.exists()

    if not duplicate:
        atomic_write(
            target,
            gzip.compress(raw, compresslevel=6, mtime=0),
        )

    return target, digest, duplicate


def acquire():
    grid = json.loads(GRID.read_text())["properties"]
    url = grid["forecastGridData"]

    if not url.startswith("https://api.weather.gov/"):
        raise ValueError("Unexpected forecast endpoint")

    request = Request(
        url,
        headers={
            "User-Agent": "SumpPi/0.1 personal weather monitoring",
            "Accept": "application/geo+json",
        },
    )

    with urlopen(request, timeout=TIMEOUT) as response:
        raw = response.read(MAX_BYTES + 1)

    if len(raw) > MAX_BYTES:
        raise ValueError("Forecast response exceeds size limit")

    data = json.loads(raw)
    properties = validate(data)

    for key in ("gridId", "gridX", "gridY"):
        if properties[key] != grid[key]:
            raise ValueError(f"Forecast grid mismatch: {key}")

    path, digest, duplicate = archive(raw, properties)

    return {
        "retrieved_at": utc_now(),
        "issued_at": properties["updateTime"],
        "valid_times": properties["validTimes"],
        "status": "ok",
        "duplicate": duplicate,
        "sha256": digest,
        "raw_bytes": len(raw),
        "archive_bytes": path.stat().st_size,
        "archive": str(path.relative_to(ROOT)),
        "qpf_coverage": analyze_coverage(
            properties["quantitativePrecipitation"]["values"]
        ),
        "qpf_intervals": len(
            properties["quantitativePrecipitation"]["values"]
        ),
    }


def main():
    state = load_state()
    previous_failures = state.get("consecutive_failures", 0)

    try:
        event = acquire()

    except Exception as exc:
        failures = previous_failures + 1

        event = {
            "retrieved_at": utc_now(),
            "status": "error",
            "error": str(exc),
            "consecutive_failures": failures,
        }

        state["consecutive_failures"] = failures
        state["last_failure"] = event
        save_state(state)
        event["notification"] = update_health(state)

        save_state(state)
        journal(event)

        print(json.dumps(event, indent=2), flush=True)
        return 1

    state["consecutive_failures"] = 0
    state["last_success"] = event
    save_state(state)
    event["notification"] = update_health(state)

    if previous_failures:
        event["recovered_after_failures"] = previous_failures

    save_state(state)
    journal(event)

    print(json.dumps(event, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
