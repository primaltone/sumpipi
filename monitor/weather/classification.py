"""Conservative precipitation classification.

Precipitation amounts remain liquid-equivalent.
Snowfall and ice accumulation are separate measurements.
"""

import json


COLORS = {
    "rain": "#60a5fa",
    "snow": "#dbeafe",
    "snow_present": "#dbeafe",
    "mixed": "#a78bfa",
    "ice": "#efb34f",
    "unknown": "#94a3b8",
    "none": "#64748b",
}


def historical_type(precipitation_mm, snowfall_mm, trace=False):
    if snowfall_mm is not None and snowfall_mm > 0:
        return "snow_present"

    if precipitation_mm is None:
        return "unknown"

    if precipitation_mm == 0 and not trace:
        return "none"

    if snowfall_mm == 0:
        return "rain_likely"

    return "unknown"


def weather_types(raw_value):
    """Decode NWS categorical weather without guessing."""

    if isinstance(raw_value, str):
        try:
            raw_value = json.loads(raw_value)
        except (ValueError, TypeError):
            return set()

    if not isinstance(raw_value, list):
        return set()

    result = set()

    for item in raw_value:
        if not isinstance(item, dict):
            continue

        weather = item.get("weather")

        if weather in {
            "rain", "rain_showers", "drizzle",
            "thunderstorms"
        }:
            result.add("rain")

        elif weather in {
            "snow", "snow_showers", "flurries",
            "snow_flurries"
        }:
            result.add("snow")

        elif weather in {
            "freezing_rain", "freezing_drizzle",
            "ice_pellets", "sleet"
        }:
            result.add("ice")

    return result


def forecast_type(point, weather_intervals):
    amount = point.get("precipitation_mm")

    if amount is None:
        return "unknown"

    if amount == 0:
        return "none"

    start = point["start_epoch"]
    end = point["end_epoch"]

    types = set()
    covered = []

    for interval in weather_intervals:
        left = max(start, interval["start_epoch"])
        right = min(end, interval["end_epoch"])

        if left >= right:
            continue

        recognized = weather_types(
            interval["raw_value_json"]
        )

        if recognized:
            types.update(recognized)
            covered.append((left, right))

    # Do not assign a definitive classification to
    # an interval with incomplete categorical coverage.
    cursor = start

    for left, right in sorted(covered):
        if left > cursor:
            return "unknown"

        cursor = max(cursor, right)

    if cursor < end:
        return "unknown"

    if len(types) > 1:
        return "mixed"

    return next(iter(types), "unknown")
