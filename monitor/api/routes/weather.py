"""Read-only historical weather and forecast endpoints."""

import sqlite3
import time

from contextlib import contextmanager, closing
from datetime import date, datetime, timedelta, timezone
from pathlib import Path

from flask import (
    Blueprint,
    current_app,
    jsonify,
    request,
)

from monitor.api.errors import APIError
from monitor.api.validation import parse_historical_request
from monitor.weather.hourly_reader import query_hourly
from monitor.weather.import_daily import STATION as GHCNH_STATION
from monitor.weather.classification import (
    historical_type,
    forecast_type,
)


blueprint = Blueprint("weather", __name__)


@contextmanager
def weather_connection():
    path = current_app.config["WEATHER_DATABASE"]

    if path is None:
        raise APIError(
            "weather_unavailable",
            "Weather database is not configured.",
            503,
        )

    deadline = (
        time.monotonic()
        + current_app.config["QUERY_TIMEOUT_SECONDS"]
    )

    try:
        uri = Path(path).resolve().as_uri() + "?mode=ro"

        with closing(sqlite3.connect(
            uri, uri=True, timeout=1
        )) as db:

            db.row_factory = sqlite3.Row

            db.execute("PRAGMA query_only=ON")

            db.set_progress_handler(
                lambda: int(
                    time.monotonic() >= deadline
                ),
                1000,
            )

            version = db.execute(
                "PRAGMA user_version"
            ).fetchone()[0]

            if version != 1:
                raise APIError(
                    "weather_unavailable",
                    "Unsupported weather database schema.",
                    503,
                )

            db.execute("BEGIN")

            yield db

    except sqlite3.Error:
        current_app.logger.exception(
            "Weather database query failed."
        )

        raise APIError(
            "weather_unavailable",
            "Weather data is temporarily unavailable.",
            503,
        ) from None


def get_location(db, provider, key):
    row = db.execute("""
        SELECT id, provider, location_key, name,
               latitude, longitude, timezone
        FROM weather_locations
        WHERE provider = ?
          AND location_key = ?
    """, (provider, key)).fetchone()

    if row is None:
        raise APIError(
            "weather_unavailable",
            "Configured weather location is unavailable.",
            503,
        )

    return dict(row)


def parse_date(value):
    try:
        result = date.fromisoformat(value)

        if result.isoformat() != value:
            raise ValueError()

        return result

    except (TypeError, ValueError):
        raise APIError(
            "invalid_parameter",
            "Expected a date in YYYY-MM-DD format.",
            400,
        ) from None


def hourly_weather_history():
    if "quality" in request.args:
        raise APIError("invalid_parameter", "Weather quality is source-defined.", 400)

    options = parse_historical_request(request.args)
    start = options.time_range.start_epoch
    end = options.time_range.end_epoch
    with weather_connection() as db:
        location = get_location(
            db, "NOAA", current_app.config["NOAA_DAILY_STATION"],
        )
        if location["location_key"] != GHCNH_STATION:
            raise APIError(
                "weather_unavailable",
                "Hourly observations are unavailable for the configured station.",
                503,
            )
        points = query_hourly(db, start, end)

    return jsonify({
        "schema_version": 1,
        "resolution": "1h",
        "location": location,
        "start_epoch": start,
        "end_epoch": end,
        "bucket_seconds": options.bucket_seconds,
        "point_count": len(points),
        "points": points,
    })


@blueprint.get("/api/v1/weather/history")
def weather_history():
    if request.args.get("resolution") == "1h":
        return hourly_weather_history()

    if set(request.args) != {"start", "end"}:
        raise APIError(
            "invalid_parameter",
            "Supply start and end dates.",
            400,
        )

    if any(
        len(request.args.getlist(key)) != 1
        for key in request.args
    ):
        raise APIError(
            "invalid_parameter",
            "Duplicate parameter.",
            400,
        )

    start = parse_date(request.args.get("start"))
    end = parse_date(request.args.get("end"))

    days = (end - start).days

    if not 1 <= days <= current_app.config["MAX_POINTS"]:
        raise APIError(
            "invalid_parameter",
            "Invalid date range or too many days.",
            400,
        )

    with weather_connection() as db:
        location = get_location(
            db,
            "NOAA",
            current_app.config["NOAA_DAILY_STATION"],
        )

        rows = db.execute("""
            SELECT observation_date,
                   precipitation_mm,
                   precipitation_trace,
                   snowfall_mm,
                   snow_depth_mm,
                   temperature_min_c,
                   temperature_max_c,
                   precipitation_attributes,
                   temperature_min_attributes,
                   temperature_max_attributes
            FROM v_weather_daily
            WHERE location_id = ?
              AND observation_date >= ?
              AND observation_date < ?
            ORDER BY observation_date
        """, (
            location["id"],
            start.isoformat(),
            end.isoformat(),
        ))

        observed = {
            row["observation_date"]: dict(row)
            for row in rows
        }

        points = []

        for offset in range(days):
            day = (
                start + timedelta(days=offset)
            ).isoformat()

            point = observed.get(day)

            if point is None:
                point = {
                    "observation_date": day,
                    "coverage_status": "missing",
                    "precipitation_inches": None,
                    "temperature_min_f": None,
                    "temperature_max_f": None,
                }

            else:
                point["coverage_status"] = "observed"

                mm = point["precipitation_mm"]

                point["precipitation_inches"] = (
                    mm / 25.4 if mm is not None else None
                )

                for field in ("min", "max"):
                    celsius = point[
                        f"temperature_{field}_c"
                    ]

                    point[f"temperature_{field}_f"] = (
                        celsius * 1.8 + 32
                        if celsius is not None else None
                    )

            point["snowfall_inches"] = (
                point["snowfall_mm"] / 25.4
                if point.get("snowfall_mm") is not None
                else None
            )

            point["snow_depth_inches"] = (
                point["snow_depth_mm"] / 25.4
                if point.get("snow_depth_mm") is not None
                else None
            )

            point["precipitation_type"] = historical_type(
                point.get("precipitation_mm"),
                point.get("snowfall_mm"),
                point.get("precipitation_trace", False),
            )

            points.append(point)

        return jsonify({
            "schema_version": 1,
            "location": location,
            "start_date": start.isoformat(),
            "end_date": end.isoformat(),
            "date_basis": "station_reported_date",
            "resolution": "1d",
            "point_count": len(points),
            "observed_days": len(observed),
            "missing_days": days - len(observed),
            "points": points,
        })


@blueprint.get("/api/v1/weather/forecast")
def weather_forecast():
    if request.args:
        raise APIError(
            "invalid_parameter",
            "Unexpected forecast parameter.",
            400,
        )

    with weather_connection() as db:
        location = get_location(
            db,
            "NWS",
            current_app.config["NWS_FORECAST_GRID"],
        )

        run = db.execute("""
            SELECT id, issued_at_utc, issued_epoch,
                   first_retrieved_at_utc,
                   last_retrieved_at_utc
            FROM v_weather_forecast_runs
            WHERE location_id = ?
              AND successful_acquisitions > 0
            ORDER BY issued_epoch DESC, id DESC
            LIMIT 1
        """, (location["id"],)).fetchone()

        if run is None:
            return jsonify({
                "schema_version": 1,
                "status": "unavailable",
                "location": location,
                "points": [],
            })

        now = datetime.now(timezone.utc).timestamp()

        age_hours = (
            now - run["issued_epoch"]
        ) / 3600

        points = [
            dict(row)
            for row in db.execute("""
                SELECT start_epoch, end_epoch,
                       precipitation_mm,
                       precipitation_inches
                FROM v_weather_forecast_qpf
                WHERE forecast_run_id = ?
                  AND end_epoch > ?
                ORDER BY start_epoch
                LIMIT 5001
            """, (run["id"], int(now)))
        ]

        if len(points) > 5000:
            raise APIError(
                "result_limit",
                "Forecast exceeds supported point limit.",
                503,
            )

        native = [
            dict(row)
            for row in db.execute("""
                SELECT variable, native_unit,
                       start_epoch, end_epoch,
                       numeric_value, raw_value_json
                FROM forecast_intervals
                WHERE forecast_run_id = ?
                  AND variable IN (
                      'weather',
                      'snowfallAmount',
                      'iceAccumulation',
                      'temperature'
                  )
                  AND end_epoch > ?
                ORDER BY variable, start_epoch
            """, (run["id"], int(now)))
        ]

        weather = [
            row for row in native
            if row["variable"] == "weather"
        ]

        for point in points:
            point["precipitation_type"] = forecast_type(
                point, weather
            )

        additional = {}

        for variable in (
            "snowfallAmount",
            "iceAccumulation",
            "temperature",
        ):
            intervals = []

            for row in native:
                if row["variable"] != variable:
                    continue

                value = row["numeric_value"]
                unit = row["native_unit"]

                if value is not None:
                    if unit == "wmoUnit:mm":
                        value /= 25.4
                    elif unit == "wmoUnit:degC":
                        value = value * 1.8 + 32
                    else:
                        value = None

                intervals.append({
                    "start_epoch": row["start_epoch"],
                    "end_epoch": row["end_epoch"],
                    "value": value,
                    "unit": (
                        "F" if variable == "temperature"
                        else "in"
                    ),
                    "native_unit": unit,
                })

            additional[variable] = intervals

        stale = (
            age_hours > 12
            or age_hours < -5 / 60
            or not points
        )

        return jsonify({
            "schema_version": 1,
            "status": "stale" if stale else "ok",
            "location": location,
            "forecast_run_id": run["id"],
            "issued_at_utc": run["issued_at_utc"],
            "last_retrieved_at_utc":
                run["last_retrieved_at_utc"],
            "age_hours": age_hours,
            "precipitation_type": "liquid_equivalent",
            "classification_method": "nws_weather_overlap",
            "native_forecast_series": additional,
            "point_count": len(points),
            "points": points,
        })
