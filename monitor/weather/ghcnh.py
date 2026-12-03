"""Acquire and import NOAA GHCNh station-year observations."""

import argparse
import csv
import fcntl
import gzip
import hashlib
import json
import math
import os
import shutil
import sqlite3
from contextlib import closing
from datetime import UTC, datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from monitor.weather.hourly_parser import parse_timestamp
from monitor.weather.import_daily import DATABASE, ROOT, STATION
from monitor.weather.import_hourly import log_error

DATASET = "noaa-ghcnh"
BASE = (
    "https://www.ncei.noaa.gov/oa/global-historical-climatology-network"
    "/hourly/access/by-year"
)
FIRST_YEAR = 2025
FIRST_TIMESTAMP = "2025-08-25T00:00:00"
MAX_BYTES = 64 * 1024 * 1024
PASSED = {"1", "5"}
METAR_SOURCES = {"220", "221", "223", "335", "343", "413"}
TEMPERATURE = "temperature"
PRECIPITATION = "precipitation"
FIELD_SUFFIXES = ("", "_Quality_Code", "_Report_Type", "_Source_Code")
REQUIRED = {"STATION", "DATE", "precipitation_Measurement_Code"} | {
    field + suffix
    for field in (TEMPERATURE, PRECIPITATION)
    for suffix in FIELD_SUFFIXES
}


def number(value):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("Non-finite measurement")
    return result


def usable_quality(code, source):
    # NCEI-decoded METARs carry observed values without a source QC code.
    return code in PASSED or (source == "413" and not code)


def parse_routine(row, year):
    if None in row or any(row.get(key) is None for key in REQUIRED):
        raise ValueError("Invalid observation width")
    if row["STATION"] != STATION:
        raise ValueError("Unexpected station")
    stamp = parse_timestamp(row["DATE"])
    if stamp.year != year:
        raise ValueError("Unexpected observation year")
    source = row["temperature_Source_Code"]
    if (stamp.minute < 45
            or row["temperature_Report_Type"] != "FM15"
            or source not in METAR_SOURCES):
        return None

    temperature = row["temperature"]
    temperature_quality = row["temperature_Quality_Code"]
    celsius = (
        number(temperature)
        if temperature and usable_quality(temperature_quality, source) else None
    )
    if celsius is not None and not -90 <= celsius <= 60:
        raise ValueError("Temperature outside plausible surface range")
    observation = (
        stamp.isoformat(), int(stamp.timestamp()), "FM-15", source,
        celsius, temperature_quality, temperature,
    )

    precipitation = row["precipitation"]
    precip_source = row["precipitation_Source_Code"]
    code = row["precipitation_Measurement_Code"]
    quality = row["precipitation_Quality_Code"]
    if (
        not precipitation
        or row["precipitation_Report_Type"] != "FM15"
        or precip_source not in METAR_SOURCES
        or not usable_quality(quality, precip_source)
        or code not in {"", "2", "T"}
    ):
        return observation, None

    trace = code in {"2", "T"}
    amount = number(precipitation)
    if amount < 0 or (trace and amount != 0):
        raise ValueError("Invalid precipitation amount or trace")
    return observation, (
        amount, code, quality, int(trace),
        json.dumps({
            "amount": precipitation, "measurement_code": code,
            "quality_code": quality, "source_code": precip_source,
        }),
    )


def import_station_year(db, path, archive_name, year, digest):
    """Replace the active station-year revision in a single transaction."""
    if db.in_transaction:
        raise RuntimeError("Import requires transaction ownership")
    try:
        db.execute("BEGIN IMMEDIATE")
        latest = db.execute("""
            SELECT id, sha256 FROM weather_sources
            WHERE dataset=? AND relative_path LIKE ?
            ORDER BY id DESC LIMIT 1
        """, (DATASET, f"{DATASET}/{year}/%")).fetchone()
        if latest and digest == latest[1]:
            db.rollback()
            return 0
        if db.execute("""
            SELECT 1 FROM weather_sources
            WHERE dataset=? AND relative_path=? AND sha256=?
        """, (DATASET, archive_name, digest)).fetchone():
            raise ValueError("NOAA returned a superseded source revision")

        location = db.execute("""
            SELECT id FROM weather_locations
            WHERE provider='NOAA' AND location_key=?
        """, (STATION,)).fetchone()
        if location is None:
            raise ValueError("Weather database has no configured NOAA station")

        source_id = db.execute("""
            INSERT INTO weather_sources
                (location_id,dataset,relative_path,sha256,size_bytes,
                 imported_at_utc,parser_version)
            VALUES (?, ?, ?, ?, ?, ?, '1.0.0')
        """, (
            location[0], DATASET, archive_name, digest, path.stat().st_size,
            datetime.now(UTC).isoformat(),
        )).lastrowid

        accepted = rejected = 0
        with path.open(newline="", encoding="utf-8-sig") as stream:
            rows = csv.DictReader(stream, delimiter="|", strict=True)
            if not REQUIRED.issubset(rows.fieldnames or ()):
                raise ValueError("Missing GHCNh fields")
            if len(rows.fieldnames) != len(set(rows.fieldnames)):
                raise ValueError("Duplicate GHCNh fields")

            for raw in rows:
                try:
                    parsed = parse_routine(raw, year)
                except (ValueError, KeyError, TypeError) as exc:
                    if raw.get("STATION") != STATION:
                        raise
                    log_error(db, source_id, rows.line_num, None,
                              "invalid_ghcnh_record", exc, raw.get("DATE"))
                    rejected += 1
                    continue
                if parsed is None or raw["DATE"] < FIRST_TIMESTAMP:
                    continue
                observation, precipitation = parsed
                observation_id = db.execute("""
                    INSERT INTO hourly_observations
                        (source_id,source_row,observation_utc,observation_epoch,
                         report_type,report_source,temperature_c,
                         temperature_quality,temperature_raw)
                    VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
                """, (source_id, rows.line_num, *observation)).lastrowid
                accepted += 1
                if precipitation is not None:
                    db.execute("""
                        INSERT INTO precipitation_observations
                            (observation_id,field_name,end_epoch,amount_mm,
                             condition_code,quality_code,is_trace,raw_value)
                        VALUES (?, 'precipitation', ?, ?, ?, ?, ?, ?)
                    """, (observation_id, observation[1], *precipitation))

        if accepted == 0:
            raise ValueError("No usable routine reports in station file")
        if latest:
            old_bounds, new_bounds = (
                db.execute("""
                    SELECT MIN(observation_epoch), MAX(observation_epoch)
                    FROM hourly_observations WHERE source_id=?
                """, (ident,)).fetchone()
                for ident in (latest[0], source_id)
            )
            if new_bounds[0] > old_bounds[0] or new_bounds[1] < old_bounds[1]:
                raise ValueError("NOAA source revision lost existing coverage")

            db.execute("""
                DELETE FROM precipitation_observations
                WHERE observation_id IN (
                    SELECT id FROM hourly_observations WHERE source_id=?
                )
            """, (latest[0],))
            db.execute("DELETE FROM hourly_observations WHERE source_id=?",
                       (latest[0],))

        db.execute("""
            UPDATE weather_sources SET record_count=?,error_count=? WHERE id=?
        """, (accepted, rejected, source_id))
        db.commit()
        return accepted
    except BaseException:
        db.rollback()
        raise


def refresh_year(db, root, year):
    directory = root / DATASET / str(year)
    directory.mkdir(parents=True, exist_ok=True)
    validator = directory / "etag"
    headers = {"User-Agent": "SumpPi/1.0 NOAA GHCNh"}
    latest = db.execute("""
        SELECT sha256 FROM weather_sources
        WHERE dataset=? AND relative_path LIKE ?
        ORDER BY id DESC LIMIT 1
    """, (DATASET, f"{DATASET}/{year}/%")).fetchone()
    if validator.exists() and latest:
        digest, separator, etag = validator.read_text().strip().partition("\n")
        if separator and digest == latest[0] and etag:
            headers["If-None-Match"] = etag

    request = Request(
        f"{BASE}/{year}/psv/GHCNh_{STATION}_{year}.psv", headers=headers,
    )
    with TemporaryDirectory(dir=directory, prefix="download-") as scratch:
        partial = Path(scratch) / "source.psv"
        digest = hashlib.sha256()
        count = 0
        started = monotonic()
        try:
            with urlopen(request, timeout=30) as response, partial.open("wb") as stream:
                if response.status != 200:
                    raise ValueError("Expected a complete NOAA station-year file")
                content_length = response.headers.get("Content-Length")
                etag = response.headers.get("ETag")
                while chunk := response.read(65536):
                    count += len(chunk)
                    if count > MAX_BYTES or monotonic() - started > 120:
                        raise ValueError("GHCNh download exceeded a resource limit")
                    stream.write(chunk)
                    digest.update(chunk)
                if content_length is not None and count != int(content_length):
                    raise ValueError("NOAA download was truncated")
        except HTTPError as error:
            if error.code == 304 and "If-None-Match" in headers:
                print(f"{year}: NOAA station file not modified")
                return 0
            raise

        sha = digest.hexdigest()
        archive = directory / f"{sha}.psv.gz"
        if not archive.exists():
            staged = Path(scratch) / "source.psv.gz"
            with partial.open("rb") as source, gzip.open(staged, "wb") as target:
                shutil.copyfileobj(source, target)
            os.replace(staged, archive)

        imported = import_station_year(
            db, partial, str(archive.relative_to(root)), year, sha,
        )
        if etag:
            staged_etag = Path(scratch) / "etag"
            staged_etag.write_text(f"{sha}\n{etag}\n")
            os.replace(staged_etag, validator)
        else:
            validator.unlink(missing_ok=True)
        return imported


def scheduled_years(now):
    return ([now.year - 1] if now.month == 1 else []) + [now.year]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--database", type=Path, default=DATABASE)
    parser.add_argument("--raw-root", type=Path, default=ROOT)
    parser.add_argument("--year", type=int, action="append")
    args = parser.parse_args()
    now = datetime.now(UTC)
    years = sorted(set(args.year or scheduled_years(now)))
    if any(year < FIRST_YEAR or year > now.year for year in years):
        parser.error(f"Supported source years are {FIRST_YEAR} through {now.year}")
    uri = args.database.resolve(strict=True).as_uri() + "?mode=rw"
    lock_dir = args.raw_root / DATASET
    lock_dir.mkdir(parents=True, exist_ok=True)
    with (lock_dir / "refresh.lock").open("a") as lock, closing(
        sqlite3.connect(uri, uri=True, timeout=5)
    ) as db:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        db.execute("PRAGMA foreign_keys=ON")
        if db.execute("PRAGMA user_version").fetchone()[0] != 1:
            raise RuntimeError("Unsupported weather database schema")
        for year in years:
            print(f"{year}: {refresh_year(db, args.raw_root, year):,} routine reports imported")


if __name__ == "__main__":
    main()
