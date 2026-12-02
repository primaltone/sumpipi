"""Dashboard API runtime configuration."""

from pathlib import Path

from monitor.api.app import create_app


def create_dashboard():
    return create_app({
        "HISTORICAL_DATABASE":
            Path.home() / "data/sumppi.db",
        "SUMMARY_DATABASE":
            None,
        "PUMP_DATABASE":
            Path.home() / "data/sumppi-pump.db",
        "WEATHER_DATABASE":
            Path.home() / "data/sumppi-weather.db",
    })
