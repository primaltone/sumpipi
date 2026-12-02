"""Quality-aware historical environmental measurements."""

from monitor.queries.database import (
    query_connection,
    fetch_bounded,
)

from monitor.summary.statistics import Statistics

from monitor.app.environment_quality import (
    classify,
    load_policy,
    sql_classification,
)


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
    policy=None,
):
    policy = policy or load_policy()

    start = options.time_range.start_epoch
    end = options.time_range.end_epoch

    expression, parameters = sql_classification(
        policy
    )

    sql = """
        SELECT id, timestamp_utc,
               temperature_centi_f,
               humidity_centi_pct,
    """ + expression + """ AS measurement_quality
        FROM environment_samples
        WHERE timestamp_utc >= ?
          AND timestamp_utc < ?
          AND time_quality = 'resolved'
    """

    parameters += (start, end)

    with query_connection(
        database, timeout_seconds
    ) as db:

        if options.resolution == "raw":

            condition = {
                "valid":
                    "measurement_quality = 'valid'",
                "suspect":
                    "measurement_quality != 'valid'",
                "all":
                    "1 = 1",
            }[options.quality]

            rows = fetch_bounded(
                db,
                "SELECT * FROM (" + sql + ") "
                "WHERE " + condition + """
                ORDER BY timestamp_utc, id
                LIMIT ?
                """,
                parameters + (
                    options.max_points + 1,
                ),
                max_rows=options.max_points,
            )

            points = []

            for row in rows:

                quality = classify(
                    row["temperature_centi_f"],
                    row["humidity_centi_pct"],
                    policy,
                )

                points.append({
                    "sample_id": row["id"],
                    "timestamp_utc":
                        row["timestamp_utc"],
                    "temperature_f":
                        row["temperature_centi_f"] / 100,
                    "humidity_pct":
                        row["humidity_centi_pct"] / 100,
                    "measurement_quality":
                        quality.status,
                    "quality_reasons":
                        list(quality.reasons),
                })

            return points

        seconds = options.bucket_seconds
        first = start // seconds * seconds

        count = (
            (end - 1) // seconds
            - start // seconds + 1
        )

        buckets = [
            {
                "temperature": Statistics(),
                "humidity": Statistics(),
                "valid": 0,
                "suspect": 0,
                "invalid": 0,
            }
            for _ in range(count)
        ]

        cursor = db.execute(
            sql + " ORDER BY timestamp_utc, id",
            parameters,
        )

        try:
            for row in cursor:

                timestamp = row["timestamp_utc"]
                index = (timestamp - first) // seconds

                bucket = buckets[index]

                quality = row["measurement_quality"]

                bucket[quality] += 1

                selected = (
                    options.quality == "all"
                    or (
                        options.quality == "valid"
                        and quality == "valid"
                    )
                    or (
                        options.quality == "suspect"
                        and quality != "valid"
                    )
                )

                if not selected:
                    continue

                bucket["temperature"].add(
                    timestamp,
                    row["temperature_centi_f"],
                )

                bucket["humidity"].add(
                    timestamp,
                    row["humidity_centi_pct"],
                )

        finally:
            cursor.close()

        points = []

        for index, bucket in enumerate(buckets):

            temperature = bucket["temperature"]
            humidity = bucket["humidity"]

            observed = (
                bucket["valid"]
                + bucket["suspect"]
                + bucket["invalid"]
            )

            points.append({
                "start_epoch": max(
                    start, first + index * seconds
                ),
                "end_epoch": min(
                    end, first + (index + 1) * seconds
                ),
                "sample_count": temperature.count,
                "selected_count": temperature.count,
                "observed_count": observed,
                "valid_count": bucket["valid"],
                "suspect_count": bucket["suspect"],
                "invalid_count": bucket["invalid"],
                "coverage_status": (
                    "observed" if temperature.count
                    else "filtered" if observed
                    else "missing"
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
