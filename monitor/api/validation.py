"""Historical API request validation."""

import re

from dataclasses import dataclass

from flask import current_app

from monitor.api.errors import APIError

from monitor.queries.time_range import (
    TimeRange,
    QueryValidationError,
    select_resolution,
)


@dataclass(frozen=True)
class HistoricalRequest:
    time_range: TimeRange
    resolution: str
    bucket_seconds: int | None
    max_points: int
    quality: str


def parse_historical_request(args):
    allowed = {
        "start",
        "end",
        "resolution",
        "max_points",
        "quality",
    }

    for name in args:
        if name not in allowed:
            raise APIError(
                "invalid_parameter",
                "Unsupported query parameter.",
            )

        if len(args.getlist(name)) != 1:
            raise APIError(
                "duplicate_parameter",
                "Query parameters must be unique.",
            )

    if "start" not in args or "end" not in args:
        raise APIError(
            "missing_parameter",
            "Start and end timestamps are required.",
        )

    raw_limit = args.get(
        "max_points",
        str(current_app.config["DEFAULT_MAX_POINTS"]),
    )

    if re.fullmatch(r"[0-9]{1,5}", raw_limit) is None:
        raise APIError(
            "invalid_parameter",
            "Invalid maximum point count.",
        )

    max_points = int(raw_limit)

    if not (
        1 <= max_points
        <= current_app.config["MAX_POINTS"]
    ):
        raise APIError(
            "invalid_parameter",
            "Maximum point count is out of range.",
        )

    quality = args.get("quality", "valid")

    if quality not in ("valid", "suspect", "all"):
        raise APIError(
            "invalid_parameter",
            "Unsupported quality filter.",
        )

    try:
        time_range = TimeRange.parse(
            args["start"],
            args["end"],
        )

        resolution, seconds = select_resolution(
            time_range,
            args.get("resolution", "auto"),
            max_points,
        )

    except QueryValidationError as exc:
        raise APIError(
            "invalid_parameter",
            str(exc),
        ) from None

    return HistoricalRequest(
        time_range=time_range,
        resolution=resolution,
        bucket_seconds=seconds,
        max_points=max_points,
        quality=quality,
    )
