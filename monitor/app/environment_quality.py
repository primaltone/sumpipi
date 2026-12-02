"""Versioned basement environmental quality policy."""

import json

from dataclasses import dataclass
from pathlib import Path


DEFAULT_CONFIG = (
    Path(__file__).resolve().parents[1]
    / "config/environment_quality.json"
)


@dataclass(frozen=True)
class QualityPolicy:
    version: str
    temperature_min: int
    temperature_max: int
    zero_humidity_suspect: bool


@dataclass(frozen=True)
class Classification:
    status: str
    reasons: tuple


def load_policy(path=DEFAULT_CONFIG):
    data = json.loads(
        Path(path).read_text()
    )

    version = data["policy_version"]
    minimum = data["temperature_min_centi_f"]
    maximum = data["temperature_max_centi_f"]
    zero = data["zero_humidity_suspect"]

    if not isinstance(version, str) or not version:
        raise ValueError("Invalid policy version.")

    if type(minimum) is not int:
        raise ValueError("Invalid minimum temperature.")

    if type(maximum) is not int:
        raise ValueError("Invalid maximum temperature.")

    if minimum >= maximum:
        raise ValueError("Invalid temperature range.")

    if type(zero) is not bool:
        raise ValueError("Invalid zero humidity policy.")

    return QualityPolicy(
        version,
        minimum,
        maximum,
        zero,
    )


def classify(temperature, humidity, policy):
    reasons = []
    invalid = False

    if humidity < 0 or humidity > 10000:
        invalid = True
        reasons.append("humidity_out_of_range")

    if humidity == 0 and policy.zero_humidity_suspect:
        reasons.append("humidity_zero")

    if temperature < policy.temperature_min:
        reasons.append("temperature_below_minimum")

    if temperature > policy.temperature_max:
        reasons.append("temperature_above_maximum")

    if temperature == 0 and humidity == 0:
        reasons.append("both_zero")

    status = (
        "invalid" if invalid
        else "suspect" if reasons
        else "valid"
    )

    return Classification(status, tuple(reasons))


def sql_classification(policy):
    """Equivalent SQL policy using bound parameters."""

    expression = """
        CASE
            WHEN humidity_centi_pct < 0
              OR humidity_centi_pct > 10000
                THEN 'invalid'
            WHEN temperature_centi_f < ?
              OR temperature_centi_f > ?
              OR (humidity_centi_pct = 0 AND ?)
              OR (temperature_centi_f = 0
                  AND humidity_centi_pct = 0)
                THEN 'suspect'
            ELSE 'valid'
        END
    """

    parameters = (
        policy.temperature_min,
        policy.temperature_max,
        int(policy.zero_humidity_suspect),
    )

    return expression, parameters
