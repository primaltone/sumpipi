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


def _weather_types(raw_value):
    """Return recognized types and whether any supplied type was unrecognized."""

    if isinstance(raw_value, str):
        try:
            raw_value = json.loads(raw_value)
        except (ValueError, TypeError):
            return set(), False

    if not isinstance(raw_value, list):
        return set(), False

    result = set()
    unrecognized = False

    for item in raw_value:
        if not isinstance(item, dict):
            continue

        weather = item.get("weather")
        if not isinstance(weather, str):
            unrecognized |= weather is not None
            continue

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

        elif weather:
            unrecognized = True

    return result, unrecognized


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
    any_unrecognized = False

    for interval in weather_intervals:
        left = max(start, interval["start_epoch"])
        right = min(end, interval["end_epoch"])

        if left >= right:
            continue

        recognized, unrecognized = _weather_types(interval["raw_value_json"])
        any_unrecognized |= unrecognized

        if recognized:
            types.update(recognized)
            covered.append((left, right))

    cursor = start
    for left, right in sorted(covered):
        if left > cursor:
            break
        cursor = max(cursor, right)

    if cursor < end:
        return "rain_likely" if types == {"rain"} and not any_unrecognized else "unknown"

    if len(types) > 1:
        return "mixed"

    return next(iter(types), "unknown")
