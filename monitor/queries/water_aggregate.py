"""Reference historical water aggregation."""

from monitor.queries.database import query_connection

from monitor.queries.time_range import (
    QueryValidationError,
    bucket_count,
)

from monitor.queries.water import (
    QUALITY_FILTERS,
    measurement_quality,
)


def new_bucket(start, end):
    return {
        "start_epoch": start,
        "end_epoch": end,
        "sample_count": 0,
        "valid_count": 0,
        "suspect_count": 0,
        "selected_count": 0,
        "sum_centi_in": 0,
        "min_centi_in": None,
        "max_centi_in": None,
        "first_centi_in": None,
        "last_centi_in": None,
        "first_sample_epoch": None,
        "last_sample_epoch": None,
        "largest_internal_gap_seconds": None,
    }


def add_sample(bucket, timestamp, height, quality):
    classification = measurement_quality(height)

    bucket["sample_count"] += 1
    bucket[classification + "_count"] += 1

    previous = bucket["last_sample_epoch"]

    if previous is None:
        bucket["first_sample_epoch"] = timestamp
    else:
        gap = timestamp - previous
        largest = bucket["largest_internal_gap_seconds"]

        bucket["largest_internal_gap_seconds"] = (
            gap if largest is None else max(largest, gap)
        )

    bucket["last_sample_epoch"] = timestamp

    if quality != "all" and quality != classification:
        return

    if bucket["selected_count"] == 0:
        bucket["first_centi_in"] = height
        bucket["min_centi_in"] = height
        bucket["max_centi_in"] = height

    bucket["selected_count"] += 1
    bucket["sum_centi_in"] += height
    bucket["last_centi_in"] = height

    bucket["min_centi_in"] = min(
        bucket["min_centi_in"], height
    )

    bucket["max_centi_in"] = max(
        bucket["max_centi_in"], height
    )


def finalize_bucket(bucket):
    result = dict(bucket)
    count = bucket["selected_count"]

    for field in ("min", "max", "first", "last"):
        value = bucket[field + "_centi_in"]

        result[field + "_in"] = (
            None if value is None else value / 100
        )

    result["average_in"] = (
        bucket["sum_centi_in"] / (count * 100)
        if count else None
    )

    result["coverage_status"] = (
        "observed" if bucket["sample_count"] else "missing"
    )

    return result


def query_water_aggregate(
    database,
    time_range,
    bucket_seconds,
    *,
    quality="valid",
    max_points=1000,
    timeout_seconds=5.0,
):
    if quality not in QUALITY_FILTERS:
        raise QueryValidationError(
            "Unsupported quality filter."
        )

    if type(bucket_seconds) is not int or bucket_seconds < 1:
        raise QueryValidationError(
            "Invalid bucket duration."
        )

    if type(max_points) is not int or not 1 <= max_points <= 5000:
        raise QueryValidationError(
            "Invalid maximum point count."
        )

    start = time_range.start_epoch
    end = time_range.end_epoch

    first = (start // bucket_seconds) * bucket_seconds

    count = (
        (end - 1) // bucket_seconds
        - start // bucket_seconds + 1
    )

    if count > max_points:
        raise QueryValidationError(
            "Requested resolution exceeds maximum points."
        )

    buckets = [
        new_bucket(
            max(start, first + i * bucket_seconds),
            min(end, first + (i + 1) * bucket_seconds),
        )
        for i in range(count)
    ]

    with query_connection(database, timeout_seconds) as db:
        cursor = db.execute("""
            SELECT timestamp_utc, water_height_centi_in
            FROM water_samples
            WHERE timestamp_utc >= ?
              AND timestamp_utc < ?
              AND time_quality = 'resolved'
            ORDER BY timestamp_utc, id
        """, (start, end))

        try:
            for row in cursor:
                timestamp = row["timestamp_utc"]

                index = (
                    (timestamp - first) // bucket_seconds
                )

                add_sample(
                    buckets[index],
                    timestamp,
                    row["water_height_centi_in"],
                    quality,
                )
        finally:
            cursor.close()

    return [
        finalize_bucket(bucket)
        for bucket in buckets
    ]
