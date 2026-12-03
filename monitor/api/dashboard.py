"""Dashboard API runtime configuration."""

from pathlib import Path

from monitor.api.app import create_app
from monitor.api.security import install
from monitor.api.owner_operations import blueprint as owner_blueprint


def create_dashboard():
    app = create_app({
        "HISTORICAL_DATABASE":
            Path.home() / "data/sumppi.db",
        "RECENT_DATABASE":
            Path.home() / "data/sumppi-recent.db",
        "SUMMARY_DATABASE":
            Path.home() / "data/sumppi-summary.db",
        "ENVIRONMENT_SUMMARY_DATABASE":
            Path.home() / "data/sumppi-environment-summary.db",
        "PUMP_DATABASE":
            Path.home() / "data/sumppi-pump.db",
        "PUMP_COVERAGE_DATABASE":
            Path.home() / "data/sumppi-pump-coverage.db",
        "WEATHER_DATABASE":
            Path.home() / "data/sumppi-weather.db",
    })

    install(app)
    app.register_blueprint(owner_blueprint)
    return app
