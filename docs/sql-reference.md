# SumpPi SQL Reference

These examples use schema version 1.

The development database is initially empty.

## Open database

    sqlite3 -readonly ~/data/sumppi-dev.db

## Configure display

    .headers on
    .mode column

## Schema revision

    SELECT * FROM schema_version;

## Record counts

    SELECT COUNT(*) FROM water_samples;
    SELECT COUNT(*) FROM environment_samples;
    SELECT COUNT(*) FROM import_errors;

## Latest water measurements

    SELECT timestamp, water_height_in, cycle_count
    FROM v_water
    ORDER BY timestamp DESC, id DESC
    LIMIT 20;

## Historical high-water measurements

    SELECT timestamp, water_height_in, cycle_count
    FROM v_water
    WHERE timestamp >= '2019-06-18'
      AND timestamp < '2019-06-19'
      AND water_height_in >= 14
    ORDER BY timestamp, id;

These are raw measurements, not confirmed alarms.

## Environmental statistics

    SELECT
        MIN(temperature_f) AS minimum_f,
        AVG(temperature_f) AS sample_mean_f,
        MAX(temperature_f) AS maximum_f,
        AVG(humidity_pct) AS sample_mean_humidity
    FROM v_environment
    WHERE timestamp >= '2019-06-18'
      AND timestamp < '2019-06-19';

These are sample-weighted statistics, not
time-weighted statistics.

## Source-file import progress

    SELECT relative_path,
           import_status,
           imported_bytes,
           size_bytes,
           valid_records,
           invalid_records
    FROM source_files
    ORDER BY relative_path;

## Export CSV

From the Linux shell:

    sqlite3 -readonly -header -csv ~/data/sumppi-dev.db \
      "SELECT * FROM v_environment
       WHERE timestamp >= '2019-06-18'
         AND timestamp < '2019-06-19'
       ORDER BY timestamp, id;" > environment.csv

## Database integrity

    PRAGMA integrity_check;
    PRAGMA foreign_key_check;

Full integrity checks may become expensive after
the historical database grows substantially.

## Important limitations

Do not calculate lifetime pump activity by summing
raw cumulative counters.

Do not blindly sum positive counter increments.

Counter restoration can appear as a large positive
increment without representing actual pump activity.

Validated pump activity queries will be added after
counter reconstruction is implemented.
