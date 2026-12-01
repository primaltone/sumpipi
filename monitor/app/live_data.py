"""Read-only interface to the existing ardupi live statistics."""

import argparse
import json
import math
import re
import time

from datetime import datetime
from decimal import Decimal
from pathlib import Path


DEFAULT_LIVE_DIR = Path("/var/www/html/rt_stats")

WATER_MAX_AGE = 10.0
ENVIRONMENT_MAX_AGE = 180.0
MAX_RECORD_BYTES = 1024
UINT64_MAX = (1 << 64) - 1

TIMESTAMP = r"(?P<timestamp>\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2})"
NUMBER = r"-?\d+(?:\.\d+)?"

SUMP_PATTERN = re.compile(
    TIMESTAMP
    + r'\s+water height: (?P<water>' + NUMBER + r')"'
    + r' sump run time: (?P<runtime>\d+\.\d{2})s'
    + r' sump cycles: (?P<cycles>\d+)'
)

ENVIRONMENT_PATTERN = re.compile(
    TIMESTAMP
    + r" temperature: (?P<temperature>" + NUMBER + r")F"
    + r" humidity: (?P<humidity>" + NUMBER + r")%"
)


def finite_number(value):
    result = float(value)

    if not math.isfinite(result):
        raise ValueError("Non-finite sensor value")

    return result


def parse_sump_record(record):
    match = SUMP_PATTERN.fullmatch(record.strip())

    if match is None:
        raise ValueError("Invalid sump record")

    cycles = int(match["cycles"])
    runtime = Decimal(match["runtime"])

    if not 0 <= cycles <= UINT64_MAX:
        raise ValueError("Cycle counter out of range")

    max_display_runtime = Decimal("18446744073709551.62")

    if not 0 <= runtime <= max_display_runtime:
        raise ValueError("Runtime out of range")

    return {
        "timestamp": datetime.fromisoformat(
            match["timestamp"]
        ).isoformat(),
        "water_height_in": finite_number(match["water"]),
        "pump_cycles": cycles,
        "pump_runtime_seconds": str(runtime),
    }


def parse_environment_record(record):
    match = ENVIRONMENT_PATTERN.fullmatch(record.strip())

    if match is None:
        raise ValueError("Invalid environment record")

    humidity = finite_number(match["humidity"])

    if not 0 <= humidity <= 100:
        raise ValueError("Humidity out of range")

    return {
        "timestamp": datetime.fromisoformat(
            match["timestamp"]
        ).isoformat(),
        "temperature_f": finite_number(
            match["temperature"]
        ),
        "humidity_percent": humidity,
    }


def read_sensor(path, parser, max_age, now=None):
    """Read one complete record and classify its freshness."""

    if now is None:
        now = time.time()

    result = {
        "status": "unknown",
        "age_seconds": None,
        "max_age_seconds": max_age,
        "data": None,
        "error": None,
        "sample_identity": None,
    }

    try:
        with Path(path).open("rb") as handle:
            raw = handle.read(MAX_RECORD_BYTES + 1)

            # Read metadata from the same open file.
            # ardupi replaces live files atomically.
            import os
            metadata = os.fstat(handle.fileno())
            modified = metadata.st_mtime

            result["sample_identity"] = (
                metadata.st_dev,
                metadata.st_ino,
                metadata.st_mtime_ns,
            )

        age = now - modified
        result["age_seconds"] = round(age, 3)

        if len(raw) > MAX_RECORD_BYTES:
            raise ValueError("Record exceeds size limit")

        result["data"] = parser(raw.decode("ascii"))

        if age < -2:
            result["status"] = "clock_error"
        elif age > max_age:
            result["status"] = "stale"
        else:
            result["status"] = "ok"

    except FileNotFoundError:
        result["status"] = "missing"
        result["error"] = "Live statistics file not found"

    except OSError as exc:
        result["status"] = "io_error"
        result["error"] = str(exc)

    except ValueError as exc:
        result["status"] = "invalid"
        result["error"] = str(exc)

    return result


def read_live_data(directory=DEFAULT_LIVE_DIR):
    directory = Path(directory)
    now = time.time()

    sump = read_sensor(
        directory / "sump_info.txt",
        parse_sump_record,
        WATER_MAX_AGE,
        now,
    )

    environment = read_sensor(
        directory / "temp_humidity.txt",
        parse_environment_record,
        ENVIRONMENT_MAX_AGE,
        now,
    )

    return {
        "schema_version": 1,
        "generated_at": datetime.fromtimestamp(
            now
        ).astimezone().isoformat(),
        "status": (
            "ok"
            if sump["status"] == environment["status"] == "ok"
            else "degraded"
        ),
        "sump": sump,
        "environment": environment,
    }


def main():
    parser = argparse.ArgumentParser(
        description="Read SumpPi live sensor statistics"
    )

    parser.add_argument(
        "--live-dir",
        type=Path,
        default=DEFAULT_LIVE_DIR,
    )

    args = parser.parse_args()

    print(json.dumps(
        read_live_data(args.live_dir),
        indent=2,
        allow_nan=False,
    ))


if __name__ == "__main__":
    main()
