"""Owner preferences for the periodic status report preview."""

import calendar
import json
import re

from datetime import datetime, timedelta
from zoneinfo import ZoneInfo


ZONE = ZoneInfo("America/New_York")
DEFAULT = {"cadence": "weekly", "time": "08:00", "weekday": 1, "month_day": 1, "enabled": False}


def validate(settings):
    if not isinstance(settings, dict) or settings.keys() not in (
        DEFAULT.keys(), DEFAULT.keys() - {"enabled"}
    ):
        raise ValueError("Provide a cadence, time, weekday and month day.")

    if type(settings.get("enabled", False)) is not bool:
        raise ValueError("Delivery must be enabled or disabled.")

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


def read_settings(db):
    if db.execute("""
        SELECT 1 FROM sqlite_master
        WHERE type='table' AND name='status_report_settings_history'
    """).fetchone():
        row = db.execute("""
            SELECT revision, settings_json, updated_at
            FROM status_report_settings_history ORDER BY revision DESC LIMIT 1
        """).fetchone()
        if row is not None:
            settings = json.loads(row[1])
            validate(settings)
            return row[0], {**DEFAULT, **settings}, row[2]

    return 0, DEFAULT.copy(), None


def occurrence(target, settings):
    # First occurrence during fall-back. Spring gaps roll forward by the
    # daylight-saving offset through the timestamp round trip.
    hour, minute = map(int, settings["time"].split(":"))
    local = datetime(target.year, target.month, target.day, hour, minute, tzinfo=ZONE)
    return datetime.fromtimestamp(local.timestamp(), ZONE)


def scheduled_day(day, settings):
    cadence = settings["cadence"]
    if cadence == "monthly":
        return shifted_month(day, 0, settings["month_day"])
    if cadence == "weekly":
        return day + timedelta(days=(settings["weekday"] - day.isoweekday()) % 7)
    return day


def shift_schedule(day, settings, count):
    if settings["cadence"] == "monthly":
        return shifted_month(day, count, settings["month_day"])
    span = 1 if settings["cadence"] == "daily" else 7
    return day + timedelta(days=count * span)


def latest_due(settings, now):
    now = now.astimezone(ZONE)
    day = scheduled_day(now.date(), settings)
    due = occurrence(day, settings)
    if due.timestamp() > now.timestamp():
        due = occurrence(shift_schedule(day, settings, -1), settings)
    return due


def next_occurrence(settings, now):
    now = now.astimezone(ZONE)
    day = scheduled_day(now.date(), settings)
    if occurrence(day, settings).timestamp() <= now.timestamp():
        day = shift_schedule(day, settings, 1)
    return occurrence(day, settings)


def report_period(settings, now=None):
    now = datetime.now(ZONE) if now is None else now.astimezone(ZONE)
    day = now.date()

    if settings["cadence"] == "monthly":
        start_day = shifted_month(day, -1, day.day)
        comparison_day = shifted_month(day, -2, day.day)
    else:
        start_day = shift_schedule(day, settings, -1)
        comparison_day = shift_schedule(day, settings, -2)

    def same_time(target):
        return now.replace(year=target.year, month=target.month, day=target.day, fold=0)

    return {
        "next_occurrence": next_occurrence(settings, now).isoformat(),
        "preview_start_epoch": int(same_time(start_day).timestamp()),
        "preview_end_epoch": int(now.timestamp()),
        "comparison_start_epoch": int(same_time(comparison_day).timestamp()),
    }


def daily_attempted(db, day):
    if not db.execute("""
        SELECT 1 FROM sqlite_master
        WHERE type='table' AND name='status_report_deliveries'
    """).fetchone():
        return False

    start = datetime.combine(day, datetime.min.time(), ZONE)
    end = datetime.combine(day + timedelta(days=1), datetime.min.time(), ZONE)
    return db.execute("""
        SELECT 1 FROM status_report_deliveries
        WHERE occurrence_epoch >= ? AND occurrence_epoch < ?
        LIMIT 1
    """, (int(start.timestamp()), int(end.timestamp()))).fetchone() is not None


def owner_report_period(db, settings, now=None):
    now = datetime.now(ZONE) if now is None else now.astimezone(ZONE)
    period = report_period(settings, now)
    if settings["cadence"] == "daily":
        day = now.date()
        handled = daily_attempted(db, day)
        target = occurrence(day + timedelta(days=int(handled)), settings)
        period["next_occurrence"] = target.isoformat()
        period["due_today"] = not handled and target.timestamp() <= now.timestamp()

    return period
