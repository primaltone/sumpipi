PRAGMA foreign_keys = ON;

BEGIN;

-- Database schema revision history.

CREATE TABLE schema_version (
    version INTEGER PRIMARY KEY,
    applied_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
    description TEXT NOT NULL
) STRICT;

-- Original log files and resumable import checkpoints.
-- Paths are relative to the configured log directory.

CREATE TABLE source_files (
    id INTEGER PRIMARY KEY,
    relative_path TEXT NOT NULL UNIQUE,
    sensor_type TEXT NOT NULL
        CHECK (sensor_type IN ('water', 'environment')),
    log_date TEXT NOT NULL,
    size_bytes INTEGER NOT NULL
        CHECK (size_bytes >= 0),
    mtime_ns INTEGER NOT NULL,
    imported_bytes INTEGER NOT NULL DEFAULT 0
        CHECK (imported_bytes >= 0),
    imported_lines INTEGER NOT NULL DEFAULT 0
        CHECK (imported_lines >= 0),
    valid_records INTEGER NOT NULL DEFAULT 0
        CHECK (valid_records >= 0),
    invalid_records INTEGER NOT NULL DEFAULT 0
        CHECK (invalid_records >= 0),
    import_status TEXT NOT NULL DEFAULT 'pending'
        CHECK (import_status IN (
            'pending',
            'partial',
            'complete',
            'error',
            'changed'
        )),
    sha256 TEXT,
    updated_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
    CHECK (imported_bytes <= size_bytes)
) STRICT;

-- Raw water measurements.
-- Heights are stored in hundredths of an inch.
-- Runtime is stored in milliseconds.
-- Overflow text preserves counters beyond SQLite's
-- signed 64-bit integer range.

CREATE TABLE water_samples (
    id INTEGER PRIMARY KEY,
    source_file_id INTEGER NOT NULL
        REFERENCES source_files(id),
    source_offset INTEGER NOT NULL
        CHECK (source_offset >= 0),
    source_line INTEGER NOT NULL
        CHECK (source_line > 0),
    timestamp_raw TEXT NOT NULL,
    timestamp_local TEXT NOT NULL,
    timestamp_utc INTEGER,
    time_quality TEXT NOT NULL DEFAULT 'unresolved'
        CHECK (time_quality IN (
            'resolved',
            'ambiguous',
            'unresolved',
            'invalid'
        )),
    water_height_centi_in INTEGER NOT NULL,
    runtime_ms INTEGER
        CHECK (runtime_ms >= 0),
    runtime_overflow_text TEXT,
    cycle_count INTEGER
        CHECK (cycle_count >= 0),
    cycles_overflow_text TEXT,
    CHECK (
        (runtime_ms IS NULL) !=
        (runtime_overflow_text IS NULL)
    ),
    CHECK (
        (cycle_count IS NULL) !=
        (cycles_overflow_text IS NULL)
    ),
    UNIQUE (source_file_id, source_offset)
) STRICT;

-- Raw environmental measurements.
-- Temperature is stored in hundredths of a degree F.
-- Relative humidity is stored in hundredths of a percent.

CREATE TABLE environment_samples (
    id INTEGER PRIMARY KEY,
    source_file_id INTEGER NOT NULL
        REFERENCES source_files(id),
    source_offset INTEGER NOT NULL
        CHECK (source_offset >= 0),
    source_line INTEGER NOT NULL
        CHECK (source_line > 0),
    timestamp_raw TEXT NOT NULL,
    timestamp_local TEXT NOT NULL,
    timestamp_utc INTEGER,
    time_quality TEXT NOT NULL DEFAULT 'unresolved'
        CHECK (time_quality IN (
            'resolved',
            'ambiguous',
            'unresolved',
            'invalid'
        )),
    temperature_centi_f INTEGER NOT NULL,
    humidity_centi_pct INTEGER NOT NULL,
    UNIQUE (source_file_id, source_offset)
) STRICT;

-- Malformed records remain traceable to original bytes.

CREATE TABLE import_errors (
    id INTEGER PRIMARY KEY,
    source_file_id INTEGER NOT NULL
        REFERENCES source_files(id),
    source_offset INTEGER NOT NULL
        CHECK (source_offset >= 0),
    source_line INTEGER NOT NULL
        CHECK (source_line > 0),
    error_type TEXT NOT NULL,
    error_detail TEXT,
    raw_record BLOB NOT NULL,
    UNIQUE (source_file_id, source_offset)
) STRICT;

-- Initial indexes. Additional indexes will be evaluated
-- during the historical import benchmark.

CREATE INDEX idx_water_local_time
    ON water_samples(timestamp_local);

CREATE INDEX idx_environment_local_time
    ON environment_samples(timestamp_local);

-- Human-readable views for direct SQL and CLI access.

CREATE VIEW v_water AS
SELECT
    id,
    timestamp_local AS timestamp,
    water_height_centi_in / 100.0 AS water_height_in,
    runtime_ms / 1000.0 AS runtime_seconds,
    cycle_count,
    runtime_overflow_text,
    cycles_overflow_text,
    time_quality,
    source_file_id,
    source_line,
    source_offset
FROM water_samples;

CREATE VIEW v_environment AS
SELECT
    id,
    timestamp_local AS timestamp,
    temperature_centi_f / 100.0 AS temperature_f,
    humidity_centi_pct / 100.0 AS humidity_pct,
    time_quality,
    source_file_id,
    source_line,
    source_offset
FROM environment_samples;

INSERT INTO schema_version (version, description)
VALUES (1, 'Initial raw historical data schema');

COMMIT;
