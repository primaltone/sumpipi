"""Environmental and reconstructed pump history."""

from flask import (
    Blueprint,
    current_app,
    jsonify,
    request,
)

from monitor.api.errors import APIError
from monitor.api.validation import parse_historical_request

from monitor.queries.database import (
    query_connection,
    fetch_bounded,
    QueryTimeoutError,
    QueryDatabaseError,
    QueryLimitError,
)

from monitor.summary.environment_reader import query_optimized_environment
from monitor.app.environment_quality import load_policy


from monitor.summary.pump_reader import query_projection
from monitor.summary.recent_pump_reader import (
    merge_recent_activity,
    merge_recent_statistics,
)
from monitor.queries.history_partition import (
    ARCHIVE_END_EPOCH,
    remaining_timeout,
)
import time
import sqlite3
from contextlib import closing, contextmanager

from monitor.db.unified_pump_coverage import (
    historical_coverage,
    recent_coverage,
    combine_coverage,
    readonly,
)


blueprint = Blueprint("history", __name__)


def database_error(exc):
    if isinstance(exc, QueryLimitError):
        return APIError(
            "result_limit",
            "Select a shorter range or coarser resolution.",
            422,
        )

    if isinstance(exc, QueryTimeoutError):
        return APIError(
            "query_timeout",
            "Historical query exceeded its deadline.",
            503,
        )

    current_app.logger.exception(
        "Historical database query failed."
    )

    return APIError(
        "database_unavailable",
        "Historical data is temporarily unavailable.",
        503,
    )


def historical_options():
    if "quality" in request.args:
        raise APIError(
            "invalid_parameter",
            "Quality filtering is not supported here.",
            400,
        )

    return parse_historical_request(request.args)



def observation_bounds(db, table, condition, parameters=()):
    """Return first and last resolved observation timestamps."""
    values = []

    for direction in ("ASC", "DESC"):
        row = db.execute(
            f"SELECT timestamp_utc FROM {table} "
            f"WHERE timestamp_utc IS NOT NULL AND ({condition}) "
            f"ORDER BY timestamp_utc {direction} LIMIT 1",
            parameters,
        ).fetchone()

        values.append(row[0] if row is not None else None)

    return values


@blueprint.get("/api/v1/history/bounds")
def history_bounds():
    from datetime import date, timedelta
    from monitor.api.routes.weather import (
        weather_connection, get_location,
    )

    if (
        set(request.args) != {"page"}
        or len(request.args.getlist("page")) != 1
    ):
        raise APIError(
            "invalid_parameter",
            "Supply one history page.",
            400,
        )

    page = request.args["page"]

    if page not in ("water", "environment", "pump", "weather"):
        raise APIError(
            "invalid_parameter",
            "Unsupported history page.",
            400,
        )

    result = {
        "schema_version": 1,
        "page": page,
        "status": "unavailable",
    }

    if page == "weather":
        with weather_connection() as db:
            location = get_location(
                db, "NOAA",
                current_app.config["NOAA_DAILY_STATION"],
            )

            first, last = db.execute("""
                SELECT MIN(observation_date),
                       MAX(observation_date)
                FROM v_weather_daily
                WHERE location_id = ?
            """, (location["id"],)).fetchone()

        if first is not None and last is not None:
            result.update(
                status="ok",
                start_date=first,
                last_observation_date=last,
                end_date=(
                    date.fromisoformat(last)
                    + timedelta(days=1)
                ).isoformat(),
                date_basis="station_reported_date",
            )

        return jsonify(result)

    table = (
        "environment_samples"
        if page == "environment"
        else "water_samples"
    )

    deadline = time.monotonic() + current_app.config[
        "QUERY_TIMEOUT_SECONDS"
    ]

    starts = []
    ends = []

    try:
        recent = current_app.config.get("RECENT_DATABASE")

        for database, partition in (
            (current_app.config["HISTORICAL_DATABASE"], "archive"),
            (recent, "recent"),
        ):
            if database is None:
                continue

            condition = "time_quality = 'resolved'"
            parameters = ()

            if recent is not None:
                condition += (
                    " AND timestamp_utc < ?"
                    if partition == "archive"
                    else " AND timestamp_utc >= ?"
                )
                parameters = (ARCHIVE_END_EPOCH,)

            with query_connection(
                database, remaining_timeout(deadline)
            ) as db:
                db.execute("BEGIN")

                first, last = observation_bounds(
                    db, table, condition, parameters
                )

            if first is not None:
                starts.append(first)

            if last is not None:
                ends.append(last)

        remaining_timeout(deadline)

        if starts and ends:
            result.update(
                status="ok",
                start_epoch=min(starts),
                last_observation_epoch=max(ends),
                end_epoch=max(ends) + 1,
                bounds_basis=(
                    "counter_observations"
                    if page == "pump"
                    else "resolved_observations"
                ),
            )

            if page == "pump":
                result["coverage_status"] = "not_evaluated"

        return jsonify(result)

    except (
        QueryLimitError,
        QueryTimeoutError,
        QueryDatabaseError,
    ) as exc:
        raise database_error(exc) from None


@blueprint.get("/api/v1/environment")
def environment():
    options = parse_historical_request(request.args)
    policy = load_policy()

    try:
        points, data_source = query_optimized_environment(
            current_app.config["HISTORICAL_DATABASE"],
            current_app.config.get("ENVIRONMENT_SUMMARY_DATABASE"),
            options,
            current_app.config["QUERY_TIMEOUT_SECONDS"],
            policy=policy,
            recent_database=current_app.config.get(
                "RECENT_DATABASE"
            ),
        )

    except (
        QueryLimitError,
        QueryTimeoutError,
        QueryDatabaseError,
    ) as exc:
        raise database_error(exc) from None

    return jsonify({
        "schema_version": 1,
        "sensor": "environment",
        "quality": options.quality,
        "quality_policy_version": policy.version,
        "data_source": data_source,
        "start_epoch": options.time_range.start_epoch,
        "end_epoch": options.time_range.end_epoch,
        "resolution": options.resolution,
        "bucket_seconds": options.bucket_seconds,
        "average_method": (
            None if options.resolution == "raw"
            else "sample_weighted"
        ),
        "point_count": len(points),
        "points": points,
    })


@contextmanager
def recent_activity_fence(database):
    """Detect external commits across separate read snapshots."""
    db = None
    try:
        db = readonly(database)
        version = db.execute(
            "PRAGMA data_version"
        ).fetchone()[0]
    except (OSError, sqlite3.Error, RuntimeError, ValueError):
        if db is not None:
            db.close()
        yield lambda: False
        return

    def unchanged():
        try:
            return db.execute(
                "PRAGMA data_version"
            ).fetchone()[0] == version
        except sqlite3.Error:
            return False

    try:
        yield unchanged
    finally:
        db.close()


def classify_pump_coverage(
    points, start, end, run, *, recent_unchanged=None
):
    """Coverage failures must not discard accepted activity."""
    historical = []
    recent_intervals = []

    index = current_app.config.get("PUMP_COVERAGE_DATABASE")
    recent = current_app.config.get("RECENT_DATABASE")

    errors = (
        OSError, sqlite3.Error, RuntimeError,
        ValueError, KeyError, TypeError,
    )

    if (
        index is not None
        and start < ARCHIVE_END_EPOCH
        and run["status"] == "complete"
    ):
        try:
            historical = historical_coverage(
                current_app.config["HISTORICAL_DATABASE"],
                index,
            )
        except errors as exc:
            current_app.logger.warning(
                "Historical pump coverage unavailable: %s", exc
            )

    if recent is not None and end > ARCHIVE_END_EPOCH:
        try:
            with closing(readonly(recent)) as db:
                recent_intervals = recent_coverage(db)
        except errors as exc:
            current_app.logger.warning(
                "Recent pump coverage unavailable: %s", exc
            )

    if (
        recent_unchanged is not None
        and not recent_unchanged()
    ):
        recent_intervals = []

    try:
        reader = combine_coverage(
            historical, recent_intervals
        )
    except errors as exc:
        current_app.logger.warning(
            "Pump coverage combination failed: %s", exc
        )
        reader = combine_coverage([], [])

    for point in points:
        point.update(reader.evaluate(
            point["start_epoch"], point["end_epoch"]
        ))
        point["coverage_continues_before"] = (
            reader.evaluate(
                point["start_epoch"] - 1,
                point["end_epoch"],
            )["coverage_status"] == "complete"
        )

    return reader.evaluate(start, end)


@blueprint.get("/api/v1/pump/activity")
def pump_activity():
    options = historical_options()

    start = options.time_range.start_epoch
    end = options.time_range.end_epoch
    deadline = time.monotonic() + current_app.config[
        "QUERY_TIMEOUT_SECONDS"
    ]
    recent = current_app.config.get("RECENT_DATABASE")
    range_coverage = None

    try:
        with query_connection(
            current_app.config["HISTORICAL_DATABASE"],
            current_app.config["QUERY_TIMEOUT_SECONDS"],
        ) as db:

            db.execute("BEGIN")

            run = db.execute("""
                SELECT id, status, algorithm_version,
                       completed_at
                FROM reconstruction_runs
                WHERE status IN ('complete', 'partial')
                ORDER BY id DESC
                LIMIT 1
            """).fetchone()

            if run is None:
                return jsonify({
                    "schema_version": 1,
                    "status": "unavailable",
                    "reason": "no_completed_reconstruction",
                    "point_count": 0,
                    "points": [],
                })

            points = query_projection(
                current_app.config["HISTORICAL_DATABASE"],
                current_app.config.get("PUMP_DATABASE"),
                run,
                options,
                current_app.config["QUERY_TIMEOUT_SECONDS"],
            )

            data_source = (
                "pump_projection"
                if points is not None
                else "historical_database"
            )

            if points is None:
                parameters = (run["id"], start, end)

                # Short ranges benefit from starting with the
                # indexed water observation timestamps.
                if end - start <= 7 * 86400:
                    where = """
                        FROM water_samples AS w
                        INDEXED BY idx_water_utc_time
                        CROSS JOIN pump_activity AS a
                        INDEXED BY idx_activity_sample_run_status
                        ON a.current_sample_id = w.id
                    """
                else:
                    where = """
                        FROM pump_activity AS a
                        JOIN water_samples AS w
                        ON w.id = a.current_sample_id
                    """

                where += """
                    WHERE a.run_id = ?
                      AND a.status = 'accepted'
                      AND w.time_quality = 'resolved'
                      AND w.timestamp_utc >= ?
                      AND w.timestamp_utc < ?
                """

                if options.resolution == "raw":
                    rows = fetch_bounded(
                        db,
                        """
                        SELECT a.id,
                               w.timestamp_utc AS recorded_completion_utc,
                               a.cycle_count, a.runtime_ms,
                               a.flags_json
                        """ + where + """
                        ORDER BY w.timestamp_utc, a.id
                        LIMIT ?
                        """,
                        parameters + (
                            options.max_points + 1,
                        ),
                        max_rows=options.max_points,
                    )

                    points = [
                        {
                            "activity_id": row["id"],
                            "completion_epoch":
                                row["recorded_completion_utc"],
                            "cycle_count": row["cycle_count"],
                            "runtime_ms": row["runtime_ms"],
                            "flags_json": row["flags_json"],
                        }
                        for row in rows
                    ]

                else:
                    seconds = options.bucket_seconds
                    first = start // seconds * seconds

                    count = (
                        (end - 1) // seconds
                        - start // seconds + 1
                    )

                    points = [
                        {
                            "start_epoch": max(
                                start, first + i * seconds
                            ),
                            "end_epoch": min(
                                end, first + (i + 1) * seconds
                            ),
                            "cycle_count": 0,
                            "runtime_ms": 0,
                            "activity_records": 0,
                            "coverage_status": "unknown",
                        }
                        for i in range(count)
                    ]

                    cursor = db.execute(
                        """
                        SELECT w.timestamp_utc AS recorded_completion_utc,
                               a.cycle_count, a.runtime_ms
                        """ + where,
                        parameters,
                    )

                    try:
                        for row in cursor:
                            index = (
                                row["recorded_completion_utc"]
                                - first
                            ) // seconds

                            point = points[index]

                            point["cycle_count"] += row[
                                "cycle_count"
                            ]

                            point["runtime_ms"] += row[
                                "runtime_ms"
                            ]

                            point["activity_records"] += 1
                    finally:
                        cursor.close()

            if recent is not None and end > ARCHIVE_END_EPOCH:
                if options.resolution == "raw":
                    points = merge_recent_activity(
                        recent, points, options, deadline
                    )
                else:
                    with recent_activity_fence(recent) as unchanged:
                        points = merge_recent_activity(
                            recent, points, options, deadline
                        )
                        range_coverage = classify_pump_coverage(
                            points, start, end, run,
                            recent_unchanged=unchanged,
                        )

                data_source = (
                    "unified_history"
                    if start < ARCHIVE_END_EPOCH
                    else "recent_database"
                )

            elif options.resolution != "raw":
                range_coverage = classify_pump_coverage(
                    points, start, end, run
                )

            remaining_timeout(deadline)

            for point in points:
                point["runtime_seconds"] = (
                    point["runtime_ms"] / 1000
                )

                point["estimated_gallons"] = (
                    point["runtime_ms"]
                    * current_app.config["PUMP_NOMINAL_GPM"]
                    / 60000
                )

            return jsonify({
                "schema_version": 1,
                "status": run["status"],
                "reconstruction_run_id": run["id"],
                "algorithm_version":
                    run["algorithm_version"],
                "start_epoch": start,
                "end_epoch": end,
                "resolution": options.resolution,
                "bucket_seconds": options.bucket_seconds,
                "data_source": data_source,
                "allocation_method":
                    "recorded_completion",
                "activity_status": "accepted",
                **({"range_coverage": range_coverage}
                   if options.resolution != "raw" else {}),
                "nominal_flow_gpm":
                    current_app.config["PUMP_NOMINAL_GPM"],
                "volume_method":
                    "estimated_from_runtime",
                "point_count": len(points),
                "points": points,
            })

    except (
        QueryLimitError,
        QueryTimeoutError,
        QueryDatabaseError,
    ) as exc:
        raise database_error(exc) from None


@blueprint.get("/api/v1/pump/statistics")
def pump_statistics():
    deadline = time.monotonic() + current_app.config[
        "QUERY_TIMEOUT_SECONDS"
    ]
    recent = current_app.config.get("RECENT_DATABASE")

    if request.args:
        raise APIError(
            "invalid_parameter",
            "Unexpected statistics parameter.",
            400,
        )

    try:
        with query_connection(
            current_app.config["HISTORICAL_DATABASE"],
            current_app.config["QUERY_TIMEOUT_SECONDS"],
        ) as db:

            db.execute("BEGIN")

            run = db.execute("""
                SELECT id, status, algorithm_version,
                       completed_at
                FROM reconstruction_runs
                WHERE status IN ('complete', 'partial')
                ORDER BY id DESC
                LIMIT 1
            """).fetchone()

            if run is None:
                return jsonify({
                    "schema_version": 1,
                    "status": "unavailable",
                    "reason": "no_completed_reconstruction",
                    "statistics": None,
                })

            rows = db.execute("""
                SELECT status,
                       COUNT(*) AS activity_records,
                       COALESCE(SUM(cycle_count), 0) AS cycles,
                       COALESCE(SUM(runtime_ms), 0) AS runtime_ms
                FROM pump_activity
                WHERE run_id = ?
                GROUP BY status
            """, (run["id"],)).fetchall()

            totals = {
                row["status"]: dict(row)
                for row in rows
            }

            empty = {
                "activity_records": 0,
                "cycles": 0,
                "runtime_ms": 0,
            }

            if recent is not None:
                totals = merge_recent_statistics(
                    recent, totals, deadline
                )

            remaining_timeout(deadline)

            accepted = totals.get("accepted", empty)
            provisional = totals.get("provisional", empty)

            cycles = accepted["cycles"]
            runtime = accepted["runtime_ms"]

            flow = current_app.config["PUMP_NOMINAL_GPM"]

            return jsonify({
                "schema_version": 1,
                "status": run["status"],
                "reconstruction_run_id": run["id"],
                "algorithm_version": run["algorithm_version"],
                "completed_at": run["completed_at"],
                "counter_scope": "reconstructed_history",
                "nominal_flow_gpm": flow,
                "volume_method": "estimated_from_runtime",
                "statistics": {
                    "lifetime_cycles": str(cycles),
                    "lifetime_runtime_ms": str(runtime),
                    "lifetime_operating_hours":
                        runtime / 3600000,
                    "average_cycle_seconds": (
                        runtime / cycles / 1000
                        if cycles else None
                    ),
                    "estimated_gallons":
                        runtime * flow / 60000,
                    "activity_records":
                        accepted["activity_records"],
                },
                "provisional": {
                    "cycles": str(provisional["cycles"]),
                    "runtime_ms": str(provisional["runtime_ms"]),
                },
                "coverage_status": "not_evaluated",
            })

    except (
        QueryLimitError,
        QueryTimeoutError,
        QueryDatabaseError,
    ) as exc:
        raise database_error(exc) from None
