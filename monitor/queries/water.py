"""Historical water-level queries."""

from monitor.queries.database import (
    query_connection,
    fetch_bounded,
)

from monitor.queries.time_range import (
    QueryValidationError,
)


SUSPECT_HEIGHT_CENTI_IN = 3200

QUALITY_FILTERS = {
    "valid": """
        AND water_height_centi_in >= 0
        AND water_height_centi_in < ?
    """,
    "suspect": """
        AND (
            water_height_centi_in < 0
            OR water_height_centi_in >= ?
        )
    """,
    "all": "",
}


def measurement_quality(height):
    if height < 0 or height >= SUSPECT_HEIGHT_CENTI_IN:
        return "suspect"

    return "valid"


def query_raw_water(
    database,
    time_range,
    *,
    quality="valid",
    max_points=1000,
    timeout_seconds=5.0,
):
    if quality not in QUALITY_FILTERS:
        raise QueryValidationError(
            "Unsupported quality filter."
        )

    if (
        not isinstance(max_points, int)
        or isinstance(max_points, bool)
        or not 1 <= max_points <= 5000
    ):
        raise QueryValidationError(
            "Maximum points must be between 1 and 5000."
        )

    parameters = [
        time_range.start_epoch,
        time_range.end_epoch,
    ]

    if quality != "all":
        parameters.append(SUSPECT_HEIGHT_CENTI_IN)

    parameters.append(max_points + 1)

    sql = """
        SELECT
            id,
            timestamp_utc,
            time_quality,
            water_height_centi_in
        FROM water_samples
        WHERE timestamp_utc >= ?
          AND timestamp_utc < ?
          AND time_quality = 'resolved'
    """ + QUALITY_FILTERS[quality] + """
        ORDER BY timestamp_utc, id
        LIMIT ?
    """

    with query_connection(
        database,
        timeout_seconds,
    ) as db:

        rows = fetch_bounded(
            db,
            sql,
            parameters,
            max_rows=max_points,
        )

    return [
        {
            "sample_id": row["id"],
            "timestamp_utc": row["timestamp_utc"],
            "time_quality": row["time_quality"],
            "water_height_in":
                row["water_height_centi_in"] / 100,
            "measurement_quality":
                measurement_quality(
                    row["water_height_centi_in"]
                ),
        }
        for row in rows
    ]
