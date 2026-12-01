"""Read-only live sensor API."""

from flask import Blueprint, current_app, jsonify

from monitor.app.live_data import read_live_data


blueprint = Blueprint("live", __name__)

PUBLIC_ERRORS = {
    "missing": "Sensor data unavailable.",
    "io_error": "Unable to read sensor data.",
    "invalid": "Invalid sensor record.",
    "stale": "Sensor data is stale.",
    "clock_error": "Sensor timestamp inconsistency.",
}


def public_sensor(sensor):
    data = sensor["data"]

    return {
        "status": sensor["status"],
        "age_seconds": sensor["age_seconds"],
        "max_age_seconds": sensor["max_age_seconds"],
        "data": dict(data) if data is not None else None,
        "error": PUBLIC_ERRORS.get(sensor["status"]),
    }


@blueprint.get("/api/v1/live")
def live():
    source = read_live_data(
        current_app.config["LIVE_DIRECTORY"]
    )

    sump = public_sensor(source["sump"])
    environment = public_sensor(source["environment"])

    sump["measurement_quality"] = "unavailable"
    environment["measurement_quality"] = "unavailable"

    if sump["data"] is not None:
        data = sump["data"]

        data["pump_cycles"] = str(data["pump_cycles"])
        data["counter_scope"] = "device"

        height = data["water_height_in"]

        if sump["status"] == "ok":
            sump["measurement_quality"] = (
                "suspect"
                if height < 0 or height >= 32.0
                else "valid"
            )

    if environment["status"] == "ok":
        environment["measurement_quality"] = "valid"

    healthy = (
        sump["status"] == "ok"
        and environment["status"] == "ok"
        and sump["measurement_quality"] == "valid"
        and environment["measurement_quality"] == "valid"
    )

    return jsonify({
        "schema_version": 1,
        "generated_at": source["generated_at"],
        "status": "ok" if healthy else "degraded",
        "sump": sump,
        "environment": environment,
    })
