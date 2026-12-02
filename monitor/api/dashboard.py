"""Dashboard API runtime configuration."""

from pathlib import Path

from monitor.api.app import create_app


def create_dashboard():
    return create_app({
        "HISTORICAL_DATABASE":
            Path.home() / "data/sumppi-dev.db",
        "SUMMARY_DATABASE":
            Path.home() / "data/sumppi-summary-dev.db",
        "WEATHER_DATABASE":
            Path.home() / "data/sumppi-weather.db",
    })
