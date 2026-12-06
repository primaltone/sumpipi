"""Stored owner settings shared by the dashboard and the alarm worker."""

from dataclasses import replace
import json

from .alarm_engine import load_config


def defaults():
    return {
        "high_water_in": 12.5,
        "critical_water_in": 16.0,
        "high_enabled": True,
        "critical_enabled": True,
        "offline_enabled": True,
        "offline_minutes": 60,
    }


def validate(settings, base):
    if not isinstance(settings, dict) or settings.keys() != defaults().keys():
        raise ValueError("Provide all alarm settings.")
    for key in ("high_enabled", "critical_enabled", "offline_enabled"):
        if type(settings[key]) is not bool:
            raise ValueError("Alarm switches must be enabled or disabled.")
    minutes = settings["offline_minutes"]
    if type(minutes) is not int or not 10 <= minutes <= 1440:
        raise ValueError("Offline delay must be between 10 and 1440 minutes.")
    return replace(base, high_water_in=settings["high_water_in"],
                   critical_water_in=settings["critical_water_in"])


def read(db, base=None):
    if base is None:
        base = load_config()
    if db.execute("""
        SELECT 1 FROM sqlite_master
        WHERE type='table' AND name='alarm_settings_history'
    """).fetchone():
        row = db.execute("""
            SELECT revision, settings_json FROM alarm_settings_history
            ORDER BY revision DESC LIMIT 1
        """).fetchone()
        if row is not None:
            settings = json.loads(row[1])
            validate(settings, base)
            return row[0], settings

    return 0, defaults()


def write(db, settings, timestamp):
    db.execute("""
        CREATE TABLE IF NOT EXISTS alarm_settings_history (
            revision INTEGER PRIMARY KEY,
            updated_at TEXT NOT NULL,
            settings_json TEXT NOT NULL
        )
    """)
    return db.execute("""
        INSERT INTO alarm_settings_history (updated_at, settings_json) VALUES (?, ?)
    """, (timestamp, json.dumps(settings, sort_keys=True))).lastrowid
