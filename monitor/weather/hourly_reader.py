"""Read hourly weather without filling gaps or adding overlapping reports."""

from collections import defaultdict

from monitor.weather.ghcnh import DATASET, usable_quality
from monitor.weather.hourly_parser import STATION as LEGACY_STATION
from monitor.weather.import_daily import STATION

HOUR = 3600


def to_fahrenheit(value):
    return value * 1.8 + 32 if value is not None else None


def query_hourly(db, start, end):
    """Display report-ending hours using separate temperature and rain samples."""
    first = start // HOUR * HOUR
    data = defaultdict(list)
    for row in db.execute("""
        SELECT s.dataset, h.observation_epoch, h.temperature_c,
               h.temperature_quality, p.amount_mm, p.is_trace,
               h.report_source, p.quality_code
        FROM hourly_observations h
        JOIN weather_sources s ON s.id=h.source_id
        JOIN weather_locations l ON l.id=s.location_id
        LEFT JOIN precipitation_observations p ON p.observation_id=h.id
          AND p.amount_mm IS NOT NULL
          AND ((s.dataset='noaa-hourly' AND p.duration_hours=1
                AND p.quality_code IN ('1','5') AND p.condition_code IN ('2','9'))
               OR (s.dataset=? AND p.field_name='precipitation'))
        WHERE h.observation_epoch >= ? AND h.observation_epoch < ?
          AND h.report_type='FM-15' AND l.provider='NOAA'
          AND ((s.dataset='noaa-hourly' AND l.location_key=?)
               OR (s.dataset=? AND l.location_key=?))
        ORDER BY h.observation_epoch, h.id, p.id
    """, (DATASET, first - HOUR, end, LEGACY_STATION, DATASET, STATION)):
        data[row[0], row[1] // HOUR * HOUR].append(tuple(row[1:]))

    result = []
    for hour in range(first, end, HOUR):
        legacy = data["noaa-hourly", hour]
        modern = data[DATASET, hour]
        preceding = data[DATASET, hour - HOUR]

        # A new-source accumulation needs consecutive routine reports.
        # This also handles the boundary between two station-year files.
        preceding_times = {row[0] for row in preceding}
        legacy_precip = [
            row for row in legacy if row[0] >= start and row[3] is not None
        ]
        precip = legacy_precip[0] if len(legacy_precip) == 1 else None
        if (
            not legacy_precip and len(modern) == 1
            and len(preceding_times) == 1
            and modern[0][0] - preceding[0][0] == HOUR
            and modern[0][0] >= start and modern[0][3] is not None
        ):
            precip = modern[0]

        # A temperature is an instant observation, independent of rain coverage.
        temperatures = [
            (row[0], row[1], row[2]) for row in legacy + modern
            if row[0] >= start and row[1] is not None
            and usable_quality(row[2], row[5])
        ]
        temperature = max(temperatures, key=lambda sample: sample[0], default=None)
        result.append({
            "start_epoch": max(hour, start),
            "end_epoch": min(hour + HOUR, end),
            "temperature_epoch": temperature[0] if temperature else None,
            "temperature_f": to_fahrenheit(temperature[1]) if temperature else None,
            "temperature_quality_reported": bool(temperature[2]) if temperature else None,
            "precipitation_end_epoch": precip[0] if precip else None,
            "precipitation_inches": precip[3] / 25.4 if precip else None,
            "precipitation_trace": bool(precip[4]) if precip else False,
            "precipitation_quality_reported": bool(precip[6]) if precip else None,
        })
    return result
