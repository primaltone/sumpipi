PRAGMA foreign_keys = ON;

BEGIN;

CREATE TABLE weather_locations (
    id INTEGER PRIMARY KEY,
    provider TEXT NOT NULL,
    location_key TEXT NOT NULL,
    location_type TEXT NOT NULL
        CHECK(location_type IN ('station', 'grid')),
    name TEXT,
    latitude REAL,
    longitude REAL,
    elevation_m REAL,
    timezone TEXT,
    UNIQUE(provider, location_key)
);

CREATE TABLE weather_sources (
    id INTEGER PRIMARY KEY,
    location_id INTEGER NOT NULL
        REFERENCES weather_locations(id),
    dataset TEXT NOT NULL,
    relative_path TEXT NOT NULL,
    sha256 TEXT NOT NULL,
    size_bytes INTEGER NOT NULL,
    imported_at_utc TEXT NOT NULL,
    parser_version TEXT NOT NULL,
    record_count INTEGER NOT NULL DEFAULT 0,
    error_count INTEGER NOT NULL DEFAULT 0,
    UNIQUE(dataset, relative_path, sha256)
);

CREATE TABLE daily_observations (
    id INTEGER PRIMARY KEY,
    source_id INTEGER NOT NULL
        REFERENCES weather_sources(id),
    source_row INTEGER NOT NULL,
    observation_date TEXT NOT NULL,
    precipitation_mm REAL,
    snowfall_mm REAL,
    snow_depth_mm REAL,
    temperature_min_c REAL,
    temperature_max_c REAL,
    precipitation_trace INTEGER NOT NULL DEFAULT 0,
    snowfall_trace INTEGER NOT NULL DEFAULT 0,
    precipitation_attributes TEXT,
    snowfall_attributes TEXT,
    snow_depth_attributes TEXT,
    temperature_min_attributes TEXT,
    temperature_max_attributes TEXT,
    raw_json TEXT NOT NULL,
    UNIQUE(source_id, source_row)
);

CREATE TABLE hourly_observations (
    id INTEGER PRIMARY KEY,
    source_id INTEGER NOT NULL
        REFERENCES weather_sources(id),
    source_row INTEGER NOT NULL,
    observation_utc TEXT NOT NULL,
    observation_epoch INTEGER NOT NULL,
    report_type TEXT NOT NULL,
    report_source TEXT,
    quality_control TEXT,
    temperature_c REAL,
    temperature_quality TEXT,
    dewpoint_c REAL,
    dewpoint_quality TEXT,
    temperature_raw TEXT,
    dewpoint_raw TEXT,
    UNIQUE(source_id, source_row)
);

CREATE TABLE precipitation_observations (
    id INTEGER PRIMARY KEY,
    observation_id INTEGER NOT NULL
        REFERENCES hourly_observations(id),
    field_name TEXT NOT NULL,
    duration_hours INTEGER,
    start_epoch INTEGER,
    end_epoch INTEGER NOT NULL,
    amount_mm REAL,
    condition_code TEXT NOT NULL,
    quality_code TEXT NOT NULL,
    is_trace INTEGER NOT NULL,
    raw_value TEXT NOT NULL,
    UNIQUE(observation_id, field_name),
    CHECK(amount_mm IS NULL OR amount_mm >= 0),
    CHECK(start_epoch IS NULL OR start_epoch < end_epoch)
);

CREATE TABLE forecast_runs (
    id INTEGER PRIMARY KEY,
    source_id INTEGER NOT NULL UNIQUE
        REFERENCES weather_sources(id),
    issued_at_utc TEXT NOT NULL,
    issued_epoch INTEGER NOT NULL,
    valid_start_epoch INTEGER NOT NULL,
    valid_end_epoch INTEGER NOT NULL,
    raw_sha256 TEXT NOT NULL,
    UNIQUE(raw_sha256),
    CHECK(valid_end_epoch > valid_start_epoch)
);

CREATE TABLE forecast_acquisitions (
    id INTEGER PRIMARY KEY,
    forecast_run_id INTEGER
        REFERENCES forecast_runs(id),
    retrieved_at_utc TEXT NOT NULL,
    retrieval_status TEXT NOT NULL,
    duplicate INTEGER,
    raw_sha256 TEXT,
    event_sha256 TEXT NOT NULL UNIQUE,
    event_json TEXT NOT NULL
);

CREATE TABLE forecast_intervals (
    id INTEGER PRIMARY KEY,
    forecast_run_id INTEGER NOT NULL
        REFERENCES forecast_runs(id),
    variable TEXT NOT NULL,
    ordinal INTEGER NOT NULL,
    native_unit TEXT,
    start_epoch INTEGER NOT NULL,
    end_epoch INTEGER NOT NULL,
    numeric_value REAL,
    raw_value_json TEXT NOT NULL,
    UNIQUE(forecast_run_id, variable, ordinal),
    CHECK(end_epoch > start_epoch)
);

CREATE TABLE weather_import_errors (
    id INTEGER PRIMARY KEY,
    source_id INTEGER NOT NULL
        REFERENCES weather_sources(id),
    source_row INTEGER,
    field_name TEXT,
    error_code TEXT NOT NULL,
    error_message TEXT NOT NULL,
    raw_value TEXT
);

CREATE INDEX idx_daily_date
    ON daily_observations(observation_date);

CREATE INDEX idx_hourly_epoch
    ON hourly_observations(observation_epoch);

CREATE INDEX idx_precip_time
    ON precipitation_observations(end_epoch, duration_hours);

CREATE INDEX idx_forecast_issued
    ON forecast_runs(issued_epoch);

CREATE INDEX idx_forecast_interval
    ON forecast_intervals(
        forecast_run_id, variable, start_epoch
    );

PRAGMA user_version = 1;

COMMIT;
