"""Parse NWS forecast validity intervals."""

import re
from datetime import datetime, timedelta, timezone

DURATION = re.compile(
    r"P(?:(?P<days>\d+)D)?"
    r"(?:T(?:(?P<hours>\d+)H)?"
    r"(?:(?P<minutes>\d+)M)?"
    r"(?:(?P<seconds>\d+(?:\.\d+)?)S)?)?"
)


def parse_duration(value):
    match = DURATION.fullmatch(value)

    if not match or value.endswith("T"):
        raise ValueError(f"Invalid duration: {value}")

    parts = {
        key: float(number or 0)
        for key, number in match.groupdict().items()
    }

    duration = timedelta(**parts)

    if duration <= timedelta(0):
        raise ValueError("Duration must be positive")

    return duration


def parse_interval(value):
    start_text, duration_text = value.split("/", 1)

    start = datetime.fromisoformat(start_text)

    if start.tzinfo is None:
        raise ValueError("Interval lacks timezone")

    start = start.astimezone(timezone.utc)
    end = start + parse_duration(duration_text)

    return start, end


def analyze_coverage(values):
    intervals = []

    for entry in values:
        start, end = parse_interval(entry["validTime"])
        intervals.append((start, end, entry["value"]))

    if not intervals:
        raise ValueError("Empty forecast series")

    intervals.sort(key=lambda item: item[0])

    gaps = []
    missing = []
    covered_seconds = 0
    known_seconds = 0
    previous_end = intervals[0][0]

    for start, end, value in intervals:

        if start < previous_end:
            raise ValueError("Overlapping forecast intervals")

        if start > previous_end:
            gaps.append({
                "start": previous_end.isoformat(),
                "end": start.isoformat(),
                "seconds": (
                    start - previous_end
                ).total_seconds(),
            })

        seconds = (end - start).total_seconds()
        covered_seconds += seconds

        if value is None:
            missing.append({
                "start": start.isoformat(),
                "end": end.isoformat(),
            })
        else:
            known_seconds += seconds

        previous_end = end

    start = intervals[0][0]
    end = intervals[-1][1]
    span = (end - start).total_seconds()

    return {
        "start": start.isoformat(),
        "end": end.isoformat(),
        "interval_count": len(intervals),
        "span_hours": span / 3600,
        "covered_hours": covered_seconds / 3600,
        "known_hours": known_seconds / 3600,
        "coverage_percent": 100 * known_seconds / span,
        "gaps": gaps,
        "missing": missing,
    }
