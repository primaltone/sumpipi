BEGIN;

CREATE TABLE reconstruction_runs (
    id INTEGER PRIMARY KEY,
    algorithm_version TEXT NOT NULL,
    started_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
    completed_at TEXT,
    status TEXT NOT NULL DEFAULT 'running'
        CHECK (status IN (
            'running', 'complete', 'failed', 'partial'
        )),
    configuration_json TEXT NOT NULL DEFAULT '{}'
        CHECK (json_valid(configuration_json)),
    notes TEXT
) STRICT;

CREATE TABLE counter_segments (
    id INTEGER PRIMARY KEY,
    run_id INTEGER NOT NULL
        REFERENCES reconstruction_runs(id),
    segment_number INTEGER NOT NULL
        CHECK (segment_number > 0),
    first_sample_id INTEGER NOT NULL
        REFERENCES water_samples(id),
    last_sample_id INTEGER
        REFERENCES water_samples(id),
    status TEXT NOT NULL
        CHECK (status IN (
            'initial', 'pending', 'confirmed',
            'restored', 'unresolved'
        )),
    UNIQUE (run_id, segment_number),
    UNIQUE (run_id, id)
) STRICT;

CREATE TABLE counter_discontinuities (
    id INTEGER PRIMARY KEY,
    run_id INTEGER NOT NULL
        REFERENCES reconstruction_runs(id),
    segment_id INTEGER NOT NULL,
    previous_sample_id INTEGER NOT NULL
        REFERENCES water_samples(id),
    current_sample_id INTEGER NOT NULL
        REFERENCES water_samples(id),
    kind TEXT NOT NULL
        CHECK (kind IN (
            'reset', 'restoration', 'inconsistent',
            'nonzero_decrease', 'possible_restoration',
            'nested_reset', 'other'
        )),
    flags_json TEXT NOT NULL DEFAULT '[]'
        CHECK (
            json_valid(flags_json)
            AND json_type(flags_json) = 'array'
        ),
    notes TEXT,
    FOREIGN KEY (run_id, segment_id)
        REFERENCES counter_segments(run_id, id),
    UNIQUE (run_id, current_sample_id),
    UNIQUE (run_id, id),
    CHECK (previous_sample_id <> current_sample_id)
) STRICT;

CREATE TABLE counter_resolutions (
    id INTEGER PRIMARY KEY,
    source_file_id INTEGER NOT NULL
        REFERENCES source_files(id),
    source_offset INTEGER NOT NULL
        CHECK (source_offset >= 0),
    expected_previous_cycles TEXT NOT NULL,
    expected_previous_runtime_ms TEXT NOT NULL,
    expected_current_cycles TEXT NOT NULL,
    expected_current_runtime_ms TEXT NOT NULL,
    decision TEXT NOT NULL
        CHECK (decision IN (
            'confirm_permanent_reset',
            'rebaseline',
            'exclude'
        )),
    reason TEXT NOT NULL
        CHECK (length(trim(reason)) > 0),
    evidence TEXT NOT NULL
        CHECK (length(trim(evidence)) > 0),
    created_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
    supersedes_id INTEGER
        REFERENCES counter_resolutions(id)
) STRICT;

CREATE TABLE pump_activity (
    id INTEGER PRIMARY KEY,
    run_id INTEGER NOT NULL
        REFERENCES reconstruction_runs(id),
    segment_id INTEGER NOT NULL,
    previous_sample_id INTEGER NOT NULL
        REFERENCES water_samples(id),
    current_sample_id INTEGER NOT NULL
        REFERENCES water_samples(id),
    cycle_count INTEGER NOT NULL
        CHECK (cycle_count > 0),
    runtime_ms INTEGER NOT NULL
        CHECK (runtime_ms > 0),
    status TEXT NOT NULL
        CHECK (status IN (
            'accepted', 'provisional', 'excluded'
        )),
    flags_json TEXT NOT NULL DEFAULT '[]'
        CHECK (
            json_valid(flags_json)
            AND json_type(flags_json) = 'array'
        ),
    FOREIGN KEY (run_id, segment_id)
        REFERENCES counter_segments(run_id, id),
    CHECK (previous_sample_id <> current_sample_id),
    UNIQUE (run_id, current_sample_id)
) STRICT;

CREATE TABLE applied_counter_resolutions (
    run_id INTEGER NOT NULL
        REFERENCES reconstruction_runs(id),
    resolution_id INTEGER NOT NULL
        REFERENCES counter_resolutions(id),
    discontinuity_id INTEGER NOT NULL,
    applied_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
    FOREIGN KEY (run_id, discontinuity_id)
        REFERENCES counter_discontinuities(run_id, id),
    PRIMARY KEY (run_id, resolution_id)
) STRICT;

CREATE INDEX idx_activity_run_status
    ON pump_activity(run_id, status);

CREATE INDEX idx_activity_runtime
    ON pump_activity(run_id, runtime_ms);

CREATE INDEX idx_discontinuities_run
    ON counter_discontinuities(run_id);

CREATE INDEX idx_resolutions_source
    ON counter_resolutions(
        source_file_id, source_offset
    );

CREATE VIEW v_pump_activity AS
SELECT
    a.id,
    a.run_id,
    a.segment_id,
    a.previous_sample_id,
    a.current_sample_id,
    p.timestamp_local AS previous_observation,
    w.timestamp_local AS recorded_completion,
    w.timestamp_utc AS recorded_completion_utc,
    w.time_quality,
    a.cycle_count,
    a.runtime_ms,
    a.runtime_ms / 1000.0 AS runtime_seconds,
    a.runtime_ms / (1000.0 * a.cycle_count)
        AS average_cycle_seconds,
    a.status,
    a.flags_json
FROM pump_activity AS a
JOIN water_samples AS w
    ON w.id = a.current_sample_id
JOIN water_samples AS p
    ON p.id = a.previous_sample_id;

CREATE VIEW v_pump_events AS
SELECT *
FROM v_pump_activity
WHERE cycle_count = 1;

CREATE VIEW v_pump_activity_intervals AS
SELECT *
FROM v_pump_activity
WHERE cycle_count > 1;

CREATE VIEW v_reconstruction_totals AS
SELECT
    run_id,
    status,
    COUNT(*) AS activity_records,
    SUM(cycle_count) AS completed_cycles,
    SUM(runtime_ms) AS runtime_ms,
    SUM(runtime_ms) / 3600000.0 AS runtime_hours
FROM pump_activity
GROUP BY run_id, status;

INSERT INTO schema_version (
    version, description
) VALUES (
    2, 'Historical pump activity and counter reconstruction'
);

COMMIT;
