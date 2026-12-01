BEGIN IMMEDIATE;

CREATE VIEW IF NOT EXISTS v_weather_daily AS
WITH ranked AS (
    SELECT
        d.*,
        s.location_id,
        s.imported_at_utc,
        ROW_NUMBER() OVER (
            PARTITION BY
                s.location_id,
                d.observation_date
            ORDER BY
                s.imported_at_utc DESC,
                s.id DESC,
                d.source_row DESC
        ) AS revision_rank
    FROM daily_observations d
    JOIN weather_sources s
        ON s.id = d.source_id
)
SELECT *
FROM ranked
WHERE revision_rank = 1;

CREATE VIEW IF NOT EXISTS
v_weather_hourly_candidates AS
SELECT
    p.id AS precipitation_id,
    h.id AS observation_id,
    s.location_id,
    h.source_id,
    h.observation_utc,
    p.start_epoch,
    p.end_epoch,
    p.end_epoch / 3600 AS utc_hour,
    p.amount_mm,
    p.amount_mm / 25.4 AS amount_inches,
    p.condition_code,
    p.quality_code,
    p.is_trace,
    p.field_name,
    h.report_type
FROM precipitation_observations p
JOIN hourly_observations h
    ON h.id = p.observation_id
JOIN weather_sources s
    ON s.id = h.source_id
WHERE h.report_type = 'FM-15'
  AND p.duration_hours = 1
  AND p.amount_mm IS NOT NULL
  AND p.quality_code IN ('1', '5')
  AND p.condition_code IN ('2', '9');

CREATE VIEW IF NOT EXISTS
v_weather_hourly_precipitation AS
WITH ranked AS (
    SELECT
        c.*,
        COUNT(*) OVER (
            PARTITION BY location_id, utc_hour
        ) AS candidate_count
    FROM v_weather_hourly_candidates c
)
SELECT *
FROM ranked
WHERE candidate_count = 1;

CREATE VIEW IF NOT EXISTS
v_weather_hourly_coverage AS
WITH RECURSIVE
bounds AS (
    SELECT
        location_id,
        MIN(utc_hour) AS first_hour,
        MAX(utc_hour) AS last_hour
    FROM v_weather_hourly_candidates
    GROUP BY location_id
),
hours(location_id, utc_hour, last_hour) AS (
    SELECT location_id, first_hour, last_hour
    FROM bounds

    UNION ALL

    SELECT location_id, utc_hour + 1, last_hour
    FROM hours
    WHERE utc_hour < last_hour
),
counts AS (
    SELECT
        location_id,
        utc_hour,
        COUNT(*) AS candidate_count
    FROM v_weather_hourly_candidates
    GROUP BY location_id, utc_hour
)
SELECT
    h.location_id,
    h.utc_hour,
    h.utc_hour * 3600 AS bucket_epoch,
    COALESCE(c.candidate_count, 0)
        AS candidate_count,
    CASE
        WHEN c.candidate_count IS NULL
            THEN 'missing'
        WHEN c.candidate_count > 1
            THEN 'ambiguous'
        ELSE 'available'
    END AS coverage_status
FROM hours h
LEFT JOIN counts c
    ON c.location_id = h.location_id
   AND c.utc_hour = h.utc_hour;

CREATE VIEW IF NOT EXISTS
v_weather_forecast_runs AS
SELECT
    r.*,
    s.location_id,
    MIN(a.retrieved_at_utc)
        AS first_retrieved_at_utc,
    MAX(a.retrieved_at_utc)
        AS last_retrieved_at_utc,
    COUNT(a.id) AS successful_acquisitions
FROM forecast_runs r
JOIN weather_sources s
    ON s.id = r.source_id
LEFT JOIN forecast_acquisitions a
    ON a.forecast_run_id = r.id
   AND a.retrieval_status = 'ok'
GROUP BY r.id;

CREATE VIEW IF NOT EXISTS
v_weather_forecast_qpf AS
SELECT
    f.forecast_run_id,
    r.location_id,
    r.issued_at_utc,
    r.issued_epoch,
    r.first_retrieved_at_utc,
    f.start_epoch,
    f.end_epoch,
    f.numeric_value AS precipitation_mm,
    f.numeric_value / 25.4
        AS precipitation_inches
FROM forecast_intervals f
JOIN v_weather_forecast_runs r
    ON r.id = f.forecast_run_id
WHERE f.variable = 'quantitativePrecipitation'
  AND f.native_unit = 'wmoUnit:mm';

COMMIT;
