"""Parse historical SumpPi ASCII log records."""

import re

from datetime import datetime, timezone, timedelta
from functools import lru_cache
from zoneinfo import ZoneInfo

LOCAL_ZONE = ZoneInfo("America/New_York")

INT64_MIN = -(2 ** 63)
INT64_MAX = 2 ** 63 - 1
UINT64_MAX = 2 ** 64 - 1

MAX_RECORD_BYTES = 4096

NUMBER = r"-?[0-9]+(?:\.[0-9]+)?"
UNSIGNED = r"[0-9]+(?:\.[0-9]+)?"

TIMESTAMP = (
    r"(?P<timestamp>"
    r"[0-9]{4}-[0-9]{2}-[0-9]{2} "
    r"[0-9]{2}:[0-9]{2}:[0-9]{2}"
    r"(?:[ \t]+UTC)?)"
)

WATER_PATTERN = re.compile(
    TIMESTAMP
    + rf'[ \t]+water height:[ \t]*(?P<height>{NUMBER})"?'
    + rf"[ \t]+sump run time:[ \t]*(?P<runtime>{UNSIGNED})s"
    + r"[ \t]+sump cycles:[ \t]*(?P<cycles>[0-9]+)"
)

ENVIRONMENT_PATTERN = re.compile(
    TIMESTAMP
    + rf"[ \t]+temperature:[ \t]*(?P<temperature>{NUMBER})F"
    + rf"[ \t]+humidity:[ \t]*(?P<humidity>{NUMBER})%"
)


class ParseError(ValueError):
    """Classified historical record parsing failure."""

    def __init__(self, code, detail):
        super().__init__(detail)
        self.code = code
        self.detail = detail


def scaled_integer(text, places):
    """Convert decimal text exactly, without floating point."""

    negative = text.startswith("-")

    if negative:
        text = text[1:]

    whole, separator, fraction = text.partition(".")

    if len(fraction) > places:
        extra = fraction[places:]

        if any(digit != "0" for digit in extra):
            raise ParseError(
                "precision",
                "Measurement exceeds supported precision"
            )

        fraction = fraction[:places]

    fraction = fraction.ljust(places, "0")

    value = int(whole) * (10 ** places)

    if fraction:
        value += int(fraction)

    return -value if negative else value


def signed_measurement(text, places):
    value = scaled_integer(text, places)

    if not INT64_MIN <= value <= INT64_MAX:
        raise ParseError(
            "numeric_range",
            "Measurement exceeds signed 64-bit range"
        )

    return value


def unsigned_counter(value):
    """Represent uint64 values in SQLite-compatible fields."""

    if not 0 <= value <= UINT64_MAX:
        raise ParseError(
            "numeric_range",
            "Counter exceeds unsigned 64-bit range"
        )

    if value <= INT64_MAX:
        return value, None

    return None, str(value)


def resolve_timestamp(raw):
    """Normalize timestamps without guessing DST ambiguity."""

    parts = raw.split()

    explicit_utc = (
        len(parts) == 3 and parts[2] == "UTC"
    )

    text = " ".join(parts[:2])

    try:
        naive = datetime.fromisoformat(text)
    except ValueError as error:
        raise ParseError(
            "timestamp",
            str(error)
        ) from error

    if explicit_utc:
        aware = naive.replace(tzinfo=timezone.utc)

        local = aware.astimezone(
            LOCAL_ZONE
        ).replace(tzinfo=None)

        return {
            "timestamp_raw": raw,
            "timestamp_local": local.isoformat(sep=" "),
            "timestamp_utc": int(aware.timestamp()),
            "time_quality": "resolved"
        }

    candidates = set()

    for fold in (0, 1):
        aware = naive.replace(
            tzinfo=LOCAL_ZONE,
            fold=fold
        )

        utc = aware.astimezone(timezone.utc)

        roundtrip = utc.astimezone(
            LOCAL_ZONE
        ).replace(tzinfo=None)

        if roundtrip == naive:
            candidates.add(int(utc.timestamp()))

    if len(candidates) == 1:
        utc_seconds = candidates.pop()
        quality = "resolved"

    elif len(candidates) == 2:
        utc_seconds = None
        quality = "ambiguous"

    else:
        utc_seconds = None
        quality = "invalid"

    return {
        "timestamp_raw": raw,
        "timestamp_local": text,
        "timestamp_utc": utc_seconds,
        "time_quality": quality
    }


@lru_cache(maxsize=32)
def daily_offset(day):
    """Cache the offset for validated non-transition days."""

    start = datetime.fromisoformat(day)
    end = start + timedelta(days=1)

    offsets = {
        point.replace(
            tzinfo=LOCAL_ZONE,
            fold=fold
        ).utcoffset()
        for point in (start, end)
        for fold in (0, 1)
    }

    if len(offsets) != 1:
        return None

    return offsets.pop()


def parse_timestamp(raw):
    """Use cached offsets within the validated historical range."""

    if (
        len(raw) != 19
        or not "2017" <= raw[:4] <= "2026"
    ):
        return resolve_timestamp(raw)

    try:
        naive = datetime.fromisoformat(raw)

        if naive.isoformat(sep=" ") != raw:
            return resolve_timestamp(raw)

        offset = daily_offset(raw[:10])

    except (ValueError, OverflowError):
        return resolve_timestamp(raw)

    if offset is None:
        return resolve_timestamp(raw)

    utc = naive.replace(
        tzinfo=timezone.utc
    ) - offset

    return {
        "timestamp_raw": raw,
        "timestamp_local": raw,
        "timestamp_utc": int(utc.timestamp()),
        "time_quality": "resolved"
    }


def decode_record(raw):
    if len(raw) > MAX_RECORD_BYTES:
        raise ParseError(
            "record_length",
            "Record exceeds parser size limit"
        )

    try:
        text = raw.decode("ascii")
    except UnicodeDecodeError as error:
        raise ParseError(
            "encoding",
            "Record contains non-ASCII bytes"
        ) from error

    text = text.rstrip("\r\n").strip(" \t")

    if not text:
        raise ParseError(
            "empty",
            "Empty record"
        )

    return text


def parse_water(raw):
    text = decode_record(raw)

    match = WATER_PATTERN.fullmatch(text)

    if match is None:
        raise ParseError(
            "format",
            "Unrecognized water record format"
        )

    values = match.groupdict()

    result = parse_timestamp(
        values["timestamp"]
    )

    runtime = scaled_integer(
        values["runtime"], 3
    )

    runtime_int, runtime_text = unsigned_counter(
        runtime
    )

    cycles_int, cycles_text = unsigned_counter(
        int(values["cycles"])
    )

    result.update({
        "water_height_centi_in": signed_measurement(
            values["height"], 2
        ),
        "runtime_ms": runtime_int,
        "runtime_overflow_text": runtime_text,
        "cycle_count": cycles_int,
        "cycles_overflow_text": cycles_text
    })

    return result


def parse_environment(raw):
    text = decode_record(raw)

    match = ENVIRONMENT_PATTERN.fullmatch(text)

    if match is None:
        raise ParseError(
            "format",
            "Unrecognized environmental record format"
        )

    values = match.groupdict()

    result = parse_timestamp(
        values["timestamp"]
    )

    result.update({
        "temperature_centi_f": signed_measurement(
            values["temperature"], 2
        ),
        "humidity_centi_pct": signed_measurement(
            values["humidity"], 2
        )
    })

    return result


def parse_record(raw, sensor_type):
    if sensor_type == "water":
        return parse_water(raw)

    if sensor_type == "environment":
        return parse_environment(raw)

    raise ParseError(
        "sensor_type",
        f"Unsupported sensor type: {sensor_type}"
    )
