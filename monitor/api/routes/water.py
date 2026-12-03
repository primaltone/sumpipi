"""Historical water-level REST endpoint."""

from flask import (
    Blueprint,
    current_app,
    jsonify,
    request,
)

from monitor.api.errors import APIError
from monitor.api.validation import parse_historical_request

from monitor.queries.database import (
    QueryTimeoutError,
    QueryLimitError,
    QueryDatabaseError,
)

from monitor.queries.time_range import QueryValidationError
from monitor.queries.water import query_raw_water
from monitor.queries.history_partition import (
    ARCHIVE_END_EPOCH,
    query_partitioned_raw,
)


from monitor.summary.query import query_optimized_water

blueprint = Blueprint("water", __name__)


@blueprint.get("/api/v1/water")
def water():
    options = parse_historical_request(request.args)

    database = current_app.config["HISTORICAL_DATABASE"]

    kwargs = {
        "quality": options.quality,
        "max_points": options.max_points,
        "timeout_seconds": current_app.config[
            "QUERY_TIMEOUT_SECONDS"
        ],
    }

    data_source = "raw_observations"

    try:
        recent = current_app.config.get("RECENT_DATABASE")

        if options.resolution == "raw":
            if (
                recent is not None
                and options.time_range.end_epoch
                    > ARCHIVE_END_EPOCH
            ):
                points = query_partitioned_raw(
                    database, recent, options.time_range,
                    lambda db, interval, limit, timeout:
                        query_raw_water(
                            db, interval,
                            quality=options.quality,
                            max_points=limit,
                            timeout_seconds=timeout,
                        ),
                    options.max_points,
                    kwargs["timeout_seconds"],
                )
                data_source = "unified_history"
            else:
                points = query_raw_water(
                    database,
                    options.time_range,
                    **kwargs,
                )
        else:
            points, data_source = query_optimized_water(
                database,
                current_app.config["SUMMARY_DATABASE"],
                options.time_range,
                options.bucket_seconds,
                recent_database=recent,
                **kwargs,
            )

    except QueryLimitError:
        raise APIError(
            "result_limit",
            "Too many observations. Select a shorter "
            "time range or coarser resolution.",
            422,
        ) from None

    except QueryTimeoutError:
        raise APIError(
            "query_timeout",
            "Historical query exceeded its deadline.",
            503,
        ) from None

    except QueryDatabaseError:
        current_app.logger.exception(
            "Historical water database query failed."
        )

        raise APIError(
            "database_unavailable",
            "Historical water data is temporarily unavailable.",
            503,
        ) from None

    except QueryValidationError as exc:
        raise APIError(
            "invalid_parameter",
            str(exc),
            400,
        ) from None

    return jsonify({
        "schema_version": 1,
        "sensor": "water",
        "unit": "in",
        "start_epoch": options.time_range.start_epoch,
        "end_epoch": options.time_range.end_epoch,
        "resolution": options.resolution,
        "bucket_seconds": options.bucket_seconds,
        "quality": options.quality,
        "point_count": len(points),
        "data_source": data_source,
        "average_method": (
            None if options.resolution == "raw"
            else "sample_weighted"
        ),
        "points": points,
    })
