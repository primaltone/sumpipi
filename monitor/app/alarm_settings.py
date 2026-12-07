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
        "water_offline_enabled": True,
        "water_fault_enabled": True,
        "water_offline_delay_seconds": 30,
        "water_offline_recovery_seconds": 10,
        "water_offline_reminder_seconds": 300,
        "water_offline_reminder_limit": None,
        "pump_ineffective_enabled": True,
        "pump_ineffective_attempts": 2,
        "pump_ineffective_drawdown_in": 0.75,
        "pump_unusual_enabled": True,
        "pump_unusual_cycles": 30,
        "pump_unusual_runtime_seconds": 240,
        "offline_minutes": 60,
    }


def validate(settings, base):
    switches = ("water_offline_enabled", "water_fault_enabled",
                "pump_ineffective_enabled", "pump_unusual_enabled")
    keys = set(defaults())
    legacy = {"high_water_in", "critical_water_in", "high_enabled",
              "critical_enabled", "offline_enabled", "offline_minutes"}
    if not isinstance(settings, dict) or not legacy <= settings.keys() <= keys:
        raise ValueError("Provide all alarm settings.")
    settings = {**defaults(), **settings}
    for key in ("high_enabled", "critical_enabled", "offline_enabled", *switches):
        if type(settings[key]) is not bool:
            raise ValueError("Alarm switches must be enabled or disabled.")
    minutes = settings["offline_minutes"]
    if type(minutes) is not int or not 10 <= minutes <= 1440:
        raise ValueError("Offline delay must be between 10 and 1440 minutes.")
    for key, lower, upper, label in (
        ("water_offline_delay_seconds", 5, 3600, "Water offline delay"),
        ("water_offline_recovery_seconds", 5, 300, "Water recovery delay"),
        ("water_offline_reminder_seconds", 60, 86400, "Water offline reminder interval"),
        ("pump_ineffective_attempts", 2, 10, "Ineffective pumping attempts"),
        ("pump_unusual_cycles", 1, 150, "Unusual pump cycle limit"),
        ("pump_unusual_runtime_seconds", 1, 900, "Unusual pump runtime limit"),
    ):
        value = settings[key]
        if type(value) is not int or not lower <= value <= upper:
            raise ValueError(f"{label} must be between {lower} and {upper} seconds.")
    limit = settings["water_offline_reminder_limit"]
    if limit is not None and (type(limit) is not int or not 0 <= limit <= 100):
        raise ValueError("Water offline reminder limit must be indefinite or 0 to 100.")
    drawdown = settings["pump_ineffective_drawdown_in"]
    if type(drawdown) not in (int, float) or not 0.25 <= drawdown <= 4:
        raise ValueError("Expected pump drawdown must be between 0.25 and 4 inches.")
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
            return row[0], {**defaults(), **settings}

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
