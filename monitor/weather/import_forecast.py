"""Import archived NWS forecasts and retrieval history."""

import gzip
import hashlib
import json
import math
import sqlite3

from datetime import datetime, timezone
from pathlib import Path

from monitor.weather.import_daily import ROOT, DATABASE
from monitor.weather.intervals import parse_interval

PARSER_VERSION = "1.0.0"

ARCHIVE = ROOT / "nws-forecasts/archive"
JOURNAL = Path.home() / "logs/weather/forecast.jsonl"

MAX_BYTES = 5 * 1024 * 1024


def epoch(stamp):
    if stamp.tzinfo is None:
        raise ValueError("Timezone required")

    return int(stamp.timestamp())


def timestamp(raw):
    stamp = datetime.fromisoformat(raw)

    if stamp.tzinfo is None:
        raise ValueError("Timezone required")

    return stamp.astimezone(timezone.utc)


def numeric(value):
    if isinstance(value, bool):
        return None

    if isinstance(value, (int, float)):
        if not math.isfinite(value):
            raise ValueError("Non-finite forecast value")

        return value

    return None


def register_location(db, properties):
    key = (
        f"{properties['gridId']}/"
        f"{properties['gridX']},"
        f"{properties['gridY']}"
    )

    db.execute("""
        INSERT INTO weather_locations (
            provider, location_key,
            location_type, name, timezone
        )
        VALUES (?, ?, ?, ?, ?)
        ON CONFLICT(provider, location_key)
        DO NOTHING
    """, (
        "NWS", key, "grid",
        f"NWS forecast grid {key}",
        "America/New_York",
    ))

    return db.execute("""
        SELECT id FROM weather_locations
        WHERE provider = ? AND location_key = ?
    """, ("NWS", key)).fetchone()[0]


def import_archive(db, path):
    compressed = path.read_bytes()

    with gzip.open(path, "rb") as stream:
        raw = stream.read(MAX_BYTES + 1)

    if len(raw) > MAX_BYTES:
        raise ValueError("Forecast exceeds size limit")

    digest = hashlib.sha256(raw).hexdigest()

    if not path.name.endswith(
        f"-{digest}.json.gz"
    ):
        raise ValueError("Archive checksum mismatch")

    data = json.loads(raw)
    p = data["properties"]

    issued = timestamp(p["updateTime"])

    valid_start, valid_end = parse_interval(
        p["validTimes"]
    )

    with db:
        db.execute("BEGIN IMMEDIATE")

        existing = db.execute("""
            SELECT id FROM forecast_runs
            WHERE raw_sha256 = ?
        """, (digest,)).fetchone()

        if existing:
            print(f"{path.name}: already imported")
            return

        location_id = register_location(db, p)

        source_id = db.execute("""
            INSERT INTO weather_sources (
                location_id, dataset,
                relative_path, sha256,
                size_bytes, imported_at_utc,
                parser_version
            )
            VALUES (?, ?, ?, ?, ?, ?, ?)
        """, (
            location_id,
            "nws-grid-forecast",
            str(path.relative_to(ROOT)),
            hashlib.sha256(compressed).hexdigest(),
            len(compressed),
            datetime.now(timezone.utc).isoformat(),
            PARSER_VERSION,
        )).lastrowid

        run_id = db.execute("""
            INSERT INTO forecast_runs (
                source_id,
                issued_at_utc,
                issued_epoch,
                valid_start_epoch,
                valid_end_epoch,
                raw_sha256
            )
            VALUES (?, ?, ?, ?, ?, ?)
        """, (
            source_id,
            issued.isoformat(),
            epoch(issued),
            epoch(valid_start),
            epoch(valid_end),
            digest,
        )).lastrowid

        count = 0

        for variable, series in p.items():
            if not isinstance(series, dict):
                continue

            if "values" not in series:
                continue

            for ordinal, item in enumerate(
                series["values"]
            ):
                start, end = parse_interval(
                    item["validTime"]
                )

                value = item["value"]

                db.execute("""
                    INSERT INTO forecast_intervals (
                        forecast_run_id,
                        variable,
                        ordinal,
                        native_unit,
                        start_epoch,
                        end_epoch,
                        numeric_value,
                        raw_value_json
                    )
                    VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                """, (
                    run_id,
                    variable,
                    ordinal,
                    series.get("uom"),
                    epoch(start),
                    epoch(end),
                    numeric(value),
                    json.dumps(value, allow_nan=False),
                ))

                count += 1

        db.execute("""
            UPDATE weather_sources
            SET record_count = ?
            WHERE id = ?
        """, (count, source_id))

    print(
        f"Forecast issued {issued.isoformat()}: "
        f"{count:,} intervals imported"
    )


def import_journal(db):
    if not JOURNAL.exists():
        print("No acquisition journal found")
        return

    added = 0
    skipped = 0
    unlinked = 0

    with db:
        db.execute("BEGIN IMMEDIATE")

        with JOURNAL.open("rb") as stream:
            for raw in stream:
                if not raw.endswith(b"\n"):
                    print("Deferred incomplete journal line")
                    break

                if not raw.strip():
                    continue

                event = json.loads(raw)

                canonical = json.dumps(
                    event,
                    sort_keys=True,
                    separators=(",", ":"),
                    allow_nan=False,
                )

                event_digest = hashlib.sha256(
                    canonical.encode()
                ).hexdigest()

                digest = event.get("sha256")

                run = db.execute("""
                    SELECT id FROM forecast_runs
                    WHERE raw_sha256 = ?
                """, (digest,)).fetchone()

                run_id = run[0] if run else None

                status = event["status"]

                if status == "ok" and run_id is None:
                    unlinked += 1
                    continue

                retrieved = timestamp(
                    event["retrieved_at"]
                ).isoformat()

                duplicate = event.get("duplicate")

                result = db.execute("""
                    INSERT INTO forecast_acquisitions (
                        forecast_run_id,
                        retrieved_at_utc,
                        retrieval_status,
                        duplicate,
                        raw_sha256,
                        event_sha256,
                        event_json
                    )
                    VALUES (?, ?, ?, ?, ?, ?, ?)
                    ON CONFLICT(event_sha256)
                    DO NOTHING
                """, (
                    run_id,
                    retrieved,
                    status,
                    None if duplicate is None
                    else int(duplicate),
                    digest,
                    event_digest,
                    canonical,
                ))

                if result.rowcount:
                    added += 1
                else:
                    skipped += 1

    print("New acquisition records:", added)
    print("Existing acquisition records:", skipped)
    print("Deferred unlinked acquisitions:", unlinked)


def main():
    uri = DATABASE.resolve().as_uri() + "?mode=rw"

    db = sqlite3.connect(uri, uri=True)

    try:
        db.execute("PRAGMA foreign_keys=ON")
        db.execute("PRAGMA busy_timeout=5000")

        version = db.execute(
            "PRAGMA user_version"
        ).fetchone()[0]

        if version != 1:
            raise RuntimeError(
                f"Unsupported schema version: {version}"
            )

        paths = sorted(ARCHIVE.rglob("*.json.gz"))

        print("Forecast archives found:", len(paths))

        for path in paths:
            import_archive(db, path)

        import_journal(db)

    finally:
        db.close()


if __name__ == "__main__":
    main()
