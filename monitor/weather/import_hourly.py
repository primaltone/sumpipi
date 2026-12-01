"""Transactional import of NOAA hourly observations."""

import csv
import hashlib
import io
import json
import sqlite3

from datetime import datetime, timezone

from monitor.weather.import_daily import ROOT, DATABASE

from monitor.weather.hourly_parser import (
    STATION,
    PRECIP_FIELDS,
    HourlyHeader,
    parse_observation,
    parse_precipitation,
)

PARSER_VERSION = "1.0.0"


def register_location(db):
    db.execute("""
        INSERT INTO weather_locations (
            provider, location_key, location_type,
            name, latitude, longitude,
            elevation_m, timezone
        )
        VALUES (?, ?, ?, ?, ?, ?, ?, ?)
        ON CONFLICT(provider, location_key)
        DO NOTHING
    """, (
        "NOAA",
        STATION,
        "station",
        "Blue Grass Airport",
        38.03391,
        -84.61138,
        293.2,
        "America/New_York",
    ))

    return db.execute("""
        SELECT id FROM weather_locations
        WHERE provider = ? AND location_key = ?
    """, ("NOAA", STATION)).fetchone()[0]


def log_error(db, source_id, row_number,
              field, code, exc, raw):

    db.execute("""
        INSERT INTO weather_import_errors (
            source_id, source_row, field_name,
            error_code, error_message, raw_value
        )
        VALUES (?, ?, ?, ?, ?, ?)
    """, (
        source_id, row_number, field,
        code, str(exc), raw,
    ))


def import_file(db, path):
    raw = path.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    relative = str(path.relative_to(ROOT))

    reader = csv.reader(
        io.TextIOWrapper(
            io.BytesIO(raw),
            encoding="utf-8-sig",
            newline="",
        ),
        strict=True,
    )

    header = HourlyHeader(next(reader))

    with db:
        db.execute("BEGIN IMMEDIATE")

        existing = db.execute("""
            SELECT id FROM weather_sources
            WHERE dataset = ?
              AND relative_path = ?
              AND sha256 = ?
        """, (
            "noaa-hourly", relative, digest
        )).fetchone()

        if existing:
            print(f"{relative}: already imported")
            return

        location_id = register_location(db)

        source_id = db.execute("""
            INSERT INTO weather_sources (
                location_id, dataset, relative_path,
                sha256, size_bytes, imported_at_utc,
                parser_version
            )
            VALUES (?, ?, ?, ?, ?, ?, ?)
        """, (
            location_id,
            "noaa-hourly",
            relative,
            digest,
            len(raw),
            datetime.now(timezone.utc).isoformat(),
            PARSER_VERSION,
        )).lastrowid

        accepted = 0
        rejected = 0
        precipitation = 0
        field_errors = 0

        for row_number, raw_row in enumerate(
            reader, start=2
        ):
            try:
                row = header.decode(raw_row)
                values = parse_observation(row)

            except (ValueError, KeyError, TypeError) as exc:
                log_error(
                    db, source_id, row_number,
                    None, "invalid_hourly_record",
                    exc, json.dumps(raw_row),
                )
                rejected += 1
                continue

            observation_id = db.execute("""
                INSERT INTO hourly_observations (
                    source_id,
                    source_row,
                    observation_utc,
                    observation_epoch,
                    report_type,
                    report_source,
                    quality_control,
                    temperature_c,
                    temperature_quality,
                    dewpoint_c,
                    dewpoint_quality,
                    temperature_raw,
                    dewpoint_raw
                )
                VALUES (
                    ?, ?, ?, ?, ?, ?, ?,
                    ?, ?, ?, ?, ?, ?
                )
            """, (
                source_id, row_number, *values
            )).lastrowid

            accepted += 1
            end_epoch = values[1]

            for field in PRECIP_FIELDS:
                encoded = row.get(field, "")

                try:
                    precip = parse_precipitation(
                        encoded, end_epoch
                    )

                except ValueError as exc:
                    log_error(
                        db, source_id, row_number,
                        field, "invalid_precipitation",
                        exc, encoded,
                    )
                    field_errors += 1
                    continue

                if precip is None:
                    continue

                db.execute("""
                    INSERT INTO precipitation_observations (
                        observation_id,
                        field_name,
                        duration_hours,
                        start_epoch,
                        end_epoch,
                        amount_mm,
                        condition_code,
                        quality_code,
                        is_trace,
                        raw_value
                    )
                    VALUES (
                        ?, ?, ?, ?, ?, ?, ?, ?, ?, ?
                    )
                """, (
                    observation_id, field, *precip
                ))

                precipitation += 1

        db.execute("""
            UPDATE weather_sources
            SET record_count = ?, error_count = ?
            WHERE id = ?
        """, (
            accepted,
            rejected + field_errors,
            source_id,
        ))

    print(
        f"{relative}: "
        f"{accepted:,} observations, "
        f"{precipitation:,} precipitation fields, "
        f"{rejected:,} rejected records, "
        f"{field_errors:,} field errors",
        flush=True,
    )


def main():
    paths = sorted(
        (ROOT / "noaa-hourly").glob("*.csv")
    )

    if not paths:
        raise SystemExit("No hourly weather files found")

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
