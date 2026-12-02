"""Historical basement environmental measurements."""

from monitor.queries.database import (
    query_connection,
    fetch_bounded,
)

from monitor.summary.statistics import Statistics


def format_statistics(stats):
    return {
        "count": stats.count,
        "min": (
            stats.minimum / 100
            if stats.count else None
        ),
        "max": (
            stats.maximum / 100
            if stats.count else None
        ),
        "average": (
            stats.average / 100
            if stats.count else None
        ),
    }


def query_environment(
    database,
    options,
    timeout_seconds=5.0,
):
    start = options.time_range.start_epoch
    end = options.time_range.end_epoch

    sql = """
        SELECT id, timestamp_utc,
               temperature_centi_f,
               humidity_centi_pct
        FROM environment_samples
        WHERE timestamp_utc >= ?
          AND timestamp_utc < ?
          AND time_quality = 'resolved'
        ORDER BY timestamp_utc, id
    """

    with query_connection(
        database, timeout_seconds
    ) as db:

        if options.resolution == "raw":
            rows = fetch_bounded(
                db,
                sql + " LIMIT ?",
                (start, end, options.max_points + 1),
                max_rows=options.max_points,
            )

            return [
                {
                    "sample_id": row["id"],
                    "timestamp_utc": row["timestamp_utc"],
                    "temperature_f":
                        row["temperature_centi_f"] / 100,
                    "humidity_pct":
                        row["humidity_centi_pct"] / 100,
                }
                for row in rows
            ]

        seconds = options.bucket_seconds
        first = start // seconds * seconds

        count = (
            (end - 1) // seconds
            - start // seconds + 1
        )

        buckets = [
            (Statistics(), Statistics())
            for _ in range(count)
        ]

        cursor = db.execute(sql, (start, end))

        try:
            for row in cursor:
                timestamp = row["timestamp_utc"]
                index = (timestamp - first) // seconds

                temperature, humidity = buckets[index]

                temperature.add(
                    timestamp,
                    row["temperature_centi_f"],
                )

                humidity.add(
                    timestamp,
                    row["humidity_centi_pct"],
                )
        finally:
            cursor.close()

        points = []

        for index, (temperature, humidity) in enumerate(
            buckets
        ):
            left = max(
                start, first + index * seconds
            )

            right = min(
                end, first + (index + 1) * seconds
            )

            points.append({
                "start_epoch": left,
                "end_epoch": right,
                "sample_count": temperature.count,
                "coverage_status": (
                    "observed"
                    if temperature.count else "missing"
                ),
                "temperature_f":
                    format_statistics(temperature),
                "humidity_pct":
                    format_statistics(humidity),
                "first_sample_epoch":
                    temperature.first_epoch,
                "last_sample_epoch":
                    temperature.last_epoch,
                "largest_internal_gap_seconds":
                    temperature.largest_gap,
            })

        return points
