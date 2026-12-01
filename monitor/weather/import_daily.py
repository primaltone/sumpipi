"""Import NOAA daily weather observations."""

import csv
import hashlib
import io
import json
import math
import sqlite3

from datetime import date, datetime, timezone
from pathlib import Path

PARSER_VERSION = "1.1.0"

ROOT = Path.home() / "weather/raw"
DATABASE = Path.home() / "data/sumppi-weather.db"
STATION = "USW00093820"

FIELDS = ("PRCP", "SNOW", "SNWD", "TMIN", "TMAX")


def measurement(raw, temperature=False):
    raw = raw.strip()

    if not raw:
        return None

    value = float(raw)

    if not math.isfinite(value):
        raise ValueError("Non-finite measurement")

    if temperature:
        return (value - 32) * 5 / 9

    if value < 0:
        raise ValueError("Negative precipitation or snow")

    return value * 25.4


def is_trace(attributes):
    return int(attributes.split(",")[0] == "T")


def parse_row(row):
    if row.get("STATION") != STATION:
        raise ValueError("Unexpected station")

    if None in row or any(v is None for v in row.values()):
        raise ValueError("Invalid CSV record width")

    day = date.fromisoformat(row["DATE"]).isoformat()

    values = {
        key: measurement(
            row[key],
            temperature=key in ("TMIN", "TMAX"),
        )
        for key in FIELDS
    }

    low = values["TMIN"]
    high = values["TMAX"]

    if low is not None and high is not None and low > high:
        raise ValueError("Minimum temperature exceeds maximum")

    attributes = {
        key: row.get(key + "_ATTRIBUTES", "")
        for key in FIELDS
    }

    return (
        day,
        values["PRCP"],
        values["SNOW"],
        values["SNWD"],
        low,
        high,
        is_trace(attributes["PRCP"]),
        is_trace(attributes["SNOW"]),
        attributes["PRCP"],
        attributes["SNOW"],
        attributes["SNWD"],
        attributes["TMIN"],
        attributes["TMAX"],
        json.dumps(row, ensure_ascii=False),
    )


def observation_changed(db, location_id, values):
    """Compare against the latest observation revision."""

    previous = db.execute("""
        SELECT
            d.precipitation_mm,
            d.snowfall_mm,
            d.snow_depth_mm,
            d.temperature_min_c,
            d.temperature_max_c,
            d.precipitation_trace,
            d.snowfall_trace,
            d.precipitation_attributes,
            d.snowfall_attributes,
            d.snow_depth_attributes,
            d.temperature_min_attributes,
            d.temperature_max_attributes
        FROM daily_observations d
        JOIN weather_sources s
            ON s.id = d.source_id
        WHERE s.location_id = ?
          AND d.observation_date = ?
        ORDER BY
            s.imported_at_utc DESC,
            s.id DESC,
            d.source_row DESC
        LIMIT 1
    """, (location_id, values[0])).fetchone()

    if previous is None:
        return True

    return tuple(previous) != tuple(values[1:-1])


def import_file(db, path):
    raw = path.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    relative = str(path.relative_to(ROOT))

    reader = csv.DictReader(
        io.StringIO(raw.decode("utf-8-sig"))
    )

    required = {"STATION", "DATE", *FIELDS}
    required.update(
        key + "_ATTRIBUTES" for key in FIELDS
    )

    header = reader.fieldnames or []

    if not required.issubset(header):
        raise ValueError("Required CSV columns missing")

    if len(header) != len(set(header)):
        raise ValueError("Duplicate daily CSV columns")

    with db:
        db.execute("BEGIN IMMEDIATE")

        existing = db.execute("""
            SELECT id FROM weather_sources
            WHERE dataset = ?
              AND relative_path = ?
              AND sha256 = ?
        """, ("noaa-daily", relative, digest)).fetchone()

        if existing:
            print(f"{relative}: already imported")
            return

        db.execute("""
            INSERT INTO weather_locations (
                provider, location_key,
                location_type, name, timezone
            )
            VALUES (?, ?, ?, ?, ?)
            ON CONFLICT(provider, location_key)
            DO NOTHING
        """, (
            "NOAA", STATION, "station",
            "Blue Grass Airport",
            "America/New_York",
        ))

        location_id = db.execute("""
            SELECT id FROM weather_locations
            WHERE provider = ? AND location_key = ?
        """, ("NOAA", STATION)).fetchone()[0]

        source_id = db.execute("""
            INSERT INTO weather_sources (
                location_id, dataset, relative_path,
                sha256, size_bytes, imported_at_utc,
                parser_version
            )
            VALUES (?, ?, ?, ?, ?, ?, ?)
        """, (
            location_id,
            "noaa-daily",
            relative,
            digest,
            len(raw),
            datetime.now(timezone.utc).isoformat(),
            PARSER_VERSION,
        )).lastrowid

        accepted = 0
        rejected = 0
        unchanged = 0
        inserted = 0

        for row_number, row in enumerate(reader, start=2):
            try:
                values = parse_row(row)

            except (ValueError, KeyError, TypeError) as exc:
                db.execute("""
                    INSERT INTO weather_import_errors (
                        source_id, source_row,
                        error_code, error_message, raw_value
                    )
                    VALUES (?, ?, ?, ?, ?)
                """, (
                    source_id,
                    row_number,
                    "invalid_daily_record",
                    str(exc),
                    json.dumps(row),
                ))

                rejected += 1
                continue

            accepted += 1

            if not observation_changed(
                db, location_id, values
            ):
                unchanged += 1
                continue

            db.execute("""
                INSERT INTO daily_observations (
                    source_id, source_row,
                    observation_date,
                    precipitation_mm,
                    snowfall_mm,
                    snow_depth_mm,
                    temperature_min_c,
                    temperature_max_c,
                    precipitation_trace,
                    snowfall_trace,
                    precipitation_attributes,
                    snowfall_attributes,
                    snow_depth_attributes,
                    temperature_min_attributes,
                    temperature_max_attributes,
                    raw_json
                )
                VALUES (
                    ?, ?, ?, ?, ?, ?, ?, ?,
                    ?, ?, ?, ?, ?, ?, ?, ?
                )
            """, (source_id, row_number, *values))

            inserted += 1

        db.execute("""
            UPDATE weather_sources
            SET record_count = ?, error_count = ?
            WHERE id = ?
        """, (accepted, rejected, source_id))

    print(f"Source: {relative}")
    print(f"SHA-256: {digest}")
    print(f"Accepted: {accepted}")
    print(f"Rejected: {rejected}")
    print(f"Unchanged: {unchanged}")
    print(f"Inserted revisions: {inserted}")


def main():
    paths = sorted(
        (ROOT / "noaa-daily").glob("*.csv")
    )

    if not paths:
        raise SystemExit("No daily weather files found")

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

        for path in paths:
            import_file(db, path)

    finally:
        db.close()


if __name__ == "__main__":
    main()
