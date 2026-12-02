"""SumpPi API configuration."""

from pathlib import Path

from monitor.app.live_data import DEFAULT_LIVE_DIR
from monitor.db.initialize import DEVELOPMENT_DATABASE


class Config:
    SUMMARY_DATABASE = None
    API_VERSION = "v1"
    HISTORICAL_DATABASE = DEVELOPMENT_DATABASE
    WEATHER_DATABASE = None
    NOAA_DAILY_STATION = "USW00093820"
    NWS_FORECAST_GRID = "LMK/91,71"
    PUMP_NOMINAL_GPM = 34.0
    LIVE_DIRECTORY = DEFAULT_LIVE_DIR

    LOCAL_TIMEZONE = "America/New_York"

    DEFAULT_MAX_POINTS = 1000
    MAX_POINTS = 5000
    QUERY_TIMEOUT_SECONDS = 5.0

    MAX_CONTENT_LENGTH = 16384

    TESTING = False
    DEBUG = False
