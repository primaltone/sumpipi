"""Build derived water summaries one UTC day at a time."""

import hashlib
import json

from datetime import datetime, timezone

from monitor.summary.water import WaterSummary
from monitor.summary.storage import write_summary


DAY = 86400


def source_signature(raw, start, end):
    """Fingerprint the exact ordered input observations."""

    digest = hashlib.sha256()
    count = 0

    cursor = raw.execute("""
        SELECT id, timestamp_utc, water_height_centi_in
        FROM water_samples
        WHERE timestamp_utc >= ?
          AND timestamp_utc < ?
          AND time_quality = 'resolved'
        ORDER BY timestamp_utc, id
    """, (start, end))

    try:
        for row in cursor:
            digest.update(
                json.dumps(
                    tuple(row),
                    separators=(",", ":"),
                ).encode("ascii") + b"\n"
            )
            count += 1
    finally:
        cursor.close()

    return digest.hexdigest(), count


def build_day(raw, destination, start):
    if type(start) is not int or start % DAY:
        raise ValueError("Expected aligned UTC day.")

    end = start + DAY

    # Keep fingerprint and generation on the same
    # consistent source database snapshot.
    if raw.in_transaction:
        raise RuntimeError(
            "Source transaction already active."
        )

    raw.execute("BEGIN")

    try:
        signature, expected_count = source_signature(
            raw, start, end
        )

        destination.execute("BEGIN IMMEDIATE")

        try:
            previous = destination.execute("""
                SELECT source_signature,
                       observation_count
                FROM water_build_checkpoint
                WHERE day_start_epoch = ?
            """, (start,)).fetchone()

            if (
                previous is not None
                and previous["source_signature"] == signature
                and previous["observation_count"] == expected_count
            ):
                destination.commit()
                return "unchanged", expected_count

            minutes = {}

            cursor = raw.execute("""
                SELECT timestamp_utc,
                       water_height_centi_in
                FROM water_samples
                WHERE timestamp_utc >= ?
                  AND timestamp_utc < ?
                  AND time_quality = 'resolved'
                ORDER BY timestamp_utc, id
            """, (start, end))

            try:
                for row in cursor:
                    timestamp = row["timestamp_utc"]
                    height = row["water_height_centi_in"]

                    minute = (timestamp // 60) * 60

                    if minute not in minutes:
                        minutes[minute] = WaterSummary()

                    minutes[minute].add(
                        timestamp, height
                    )
            finally:
                cursor.close()

            hours = {}
            daily = WaterSummary()

            for minute, summary in sorted(minutes.items()):
                hour = (minute // 3600) * 3600

                if hour not in hours:
                    hours[hour] = WaterSummary()

                hours[hour].merge(summary)
                daily.merge(summary)

            if daily.observed.count != expected_count:
                raise RuntimeError(
                    "Source observation count mismatch."
                )

            for resolution in (60, 3600, DAY):
                destination.execute("""
                    DELETE FROM water_summary
                    WHERE resolution_seconds = ?
                      AND bucket_start_epoch >= ?
                      AND bucket_start_epoch < ?
                """, (resolution, start, end))

            for minute, summary in sorted(minutes.items()):
                write_summary(
                    destination, 60, minute, summary
                )

            for hour, summary in sorted(hours.items()):
                write_summary(
                    destination, 3600, hour, summary
                )

            if daily.observed.count:
                write_summary(
                    destination, DAY, start, daily
                )

            destination.execute("""
                INSERT INTO water_build_checkpoint
                VALUES (?, ?, ?, ?)
                ON CONFLICT(day_start_epoch)
                DO UPDATE SET
                    source_signature =
                        excluded.source_signature,
                    observation_count =
                        excluded.observation_count,
                    completed_at_utc =
                        excluded.completed_at_utc
            """, (
                start,
                signature,
                expected_count,
                datetime.now(timezone.utc).isoformat(),
            ))

            destination.commit()

            return "built", expected_count

        except BaseException:
            destination.rollback()
            raise

    finally:
        raw.rollback()
