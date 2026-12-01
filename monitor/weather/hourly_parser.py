"""Decode NOAA Integrated Surface Data observations."""

import re

from datetime import datetime, timezone

STATION = "72422093820"

PRECIP_FIELDS = ("AA1", "AA2", "AA3", "AA4")


class HourlyHeader:

    def __init__(self, header):
        self.width = len(header)
        self.positions = {}

        for index, name in enumerate(header):
            self.positions.setdefault(name, []).append(index)

        required = {
            "STATION", "DATE", "REPORT_TYPE",
            "SOURCE", "QUALITY_CONTROL",
            "TMP", "DEW", "AA1",
        }

        missing = required - self.positions.keys()

        if missing:
            raise ValueError(
                f"Missing columns: {sorted(missing)}"
            )

    def decode(self, row):
        if len(row) != self.width:
            raise ValueError("Invalid CSV record width")

        result = {}

        for name, indexes in self.positions.items():
            values = {row[i].strip() for i in indexes}

            if len(values) != 1:
                raise ValueError(
                    f"Conflicting duplicate column: {name}"
                )

            result[name] = row[indexes[0]].strip()

        return result


def parse_timestamp(raw):
    if not re.fullmatch(
        r"\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}",
        raw,
    ):
        raise ValueError("Invalid observation timestamp")

    stamp = datetime.fromisoformat(raw)
    return stamp.replace(tzinfo=timezone.utc)


def parse_temperature(raw):
    if not raw:
        return None, None

    if not re.fullmatch(r"[+-]\d{4},[A-Z0-9]", raw):
        raise ValueError("Invalid temperature field")

    value, quality = raw.split(",")

    if value == "+9999":
        return None, quality

    return int(value) / 10, quality


def parse_precipitation(raw, end_epoch):
    if not raw:
        return None

    if not re.fullmatch(
        r"\d{2},\d{4},[A-Z0-9],[A-Z0-9]",
        raw,
    ):
        raise ValueError("Invalid precipitation field")

    duration, amount, condition, quality = raw.split(",")

    hours = int(duration)

    if hours == 99:
        hours = None
    elif hours == 0:
        raise ValueError("Zero accumulation duration")

    amount_mm = (
        None if amount == "9999"
        else int(amount) / 10
    )

    start_epoch = (
        None if hours is None
        else end_epoch - hours * 3600
    )

    return (
        hours,
        start_epoch,
        end_epoch,
        amount_mm,
        condition,
        quality,
        int(condition == "2"),
        raw,
    )


def parse_observation(row):
    if row["STATION"] != STATION:
        raise ValueError("Unexpected hourly station")

    stamp = parse_timestamp(row["DATE"])
    epoch = int(stamp.timestamp())

    report_type = row["REPORT_TYPE"]

    if not report_type:
        raise ValueError("Missing report type")

    temperature, temperature_quality = parse_temperature(
        row["TMP"]
    )

    dewpoint, dewpoint_quality = parse_temperature(
        row["DEW"]
    )

    return (
        stamp.isoformat(),
        epoch,
        report_type,
        row["SOURCE"],
        row["QUALITY_CONTROL"],
        temperature,
        temperature_quality,
        dewpoint,
        dewpoint_quality,
        row["TMP"],
        row["DEW"],
    )
