"""Owner preferences for the periodic status report preview."""

import calendar
import re

from datetime import datetime, timedelta
from zoneinfo import ZoneInfo


ZONE = ZoneInfo("America/New_York")
DEFAULT = {"cadence": "weekly", "time": "08:00", "weekday": 1, "month_day": 1}


def validate(settings):
    if not isinstance(settings, dict) or settings.keys() != DEFAULT.keys():
        raise ValueError("Provide a cadence, time, weekday and month day.")

    if settings["cadence"] not in ("daily", "weekly", "monthly"):
        raise ValueError("Choose daily, weekly or monthly.")

    if not isinstance(settings["time"], str) or not re.fullmatch(
        r"(?:[01][0-9]|2[0-3]):[0-5][0-9]", settings["time"]
    ):
        raise ValueError("Time must be in 24-hour HH:MM format.")

    for field, limit in (("weekday", 7), ("month_day", 31)):
        if type(settings[field]) is not int or not 1 <= settings[field] <= limit:
            raise ValueError(f"Choose a valid {field.replace('_', ' ')}.")


def shifted_month(day, offset, desired_day):
    year, month = divmod(day.year * 12 + day.month - 1 + offset, 12)
    month += 1
    return day.replace(
        year=year, month=month,
        day=min(desired_day, calendar.monthrange(year, month)[1]),
    )


def report_period(settings, now=None):
    now = datetime.now(ZONE) if now is None else now.astimezone(ZONE)
    day = now.date()
    cadence = settings["cadence"]
    hour, minute = map(int, settings["time"].split(":"))

    def occurrence(target):
        # First occurrence during fall-back. Spring gaps roll forward
        # by the DST offset through the timestamp round trip.
        local = datetime(target.year, target.month, target.day, hour, minute, tzinfo=ZONE)
        return datetime.fromtimestamp(local.timestamp(), ZONE)

    if cadence == "monthly":
        next_day = shifted_month(day, 0, settings["month_day"])
        if occurrence(next_day).timestamp() <= now.timestamp():
            next_day = shifted_month(day, 1, settings["month_day"])
        start_day = shifted_month(day, -1, day.day)
        comparison_day = shifted_month(day, -2, day.day)
    else:
        span = 1 if cadence == "daily" else 7
        offset = 0 if cadence == "daily" else (settings["weekday"] - day.isoweekday()) % 7
        next_day = day + timedelta(days=offset)
        if occurrence(next_day).timestamp() <= now.timestamp():
            next_day += timedelta(days=span)
        start_day = day - timedelta(days=span)
        comparison_day = day - timedelta(days=2 * span)

    def same_time(target):
        return now.replace(year=target.year, month=target.month, day=target.day, fold=0)

    return {
        "next_occurrence": occurrence(next_day).isoformat(),
        "preview_start_epoch": int(same_time(start_day).timestamp()),
        "preview_end_epoch": int(now.timestamp()),
        "comparison_start_epoch": int(same_time(comparison_day).timestamp()),
    }
