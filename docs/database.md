# SumpPi Database Architecture

## Purpose

Provide efficient historical queries, pump activity
analysis, environmental statistics, incident tracking
and dashboard visualization without modifying the
Arduino firmware or production C acquisition service.

The original ASCII logs remain the authoritative
historical source and will continue to be generated.

## Technology

- SQLite 3.46.1 on Raspberry Pi OS Trixie.
- Python standard-library sqlite3 interface.
- Native sqlite3 command-line utility.
- WAL journal mode.
- STRICT tables.
- Foreign keys enabled per connection.
- Read-only connections by default.
- Five-second database busy timeout.

## Database locations

Development:
    /home/pi/data/sumppi-dev.db

Planned production:
    /home/pi/data/sumppi.db

Database files are stored outside the Git repository.

## Schema version 1

The authoritative SQL definition is:

    monitor/db/schema.sql

Tables:

| Table | Purpose |
|---|---|
| schema_version | Schema revision history |
| source_files | Source provenance and import checkpoints |
| water_samples | Raw water measurements and counters |
| environment_samples | Raw environmental measurements |
| import_errors | Malformed source records |

Views:

| View | Purpose |
|---|---|
| v_water | Human-readable water measurements |
| v_environment | Human-readable environmental measurements |

## Measurement representation

Water height is stored in hundredths of an inch.
Temperature is stored in hundredths of a degree F.
Humidity is stored in hundredths of a percent.
Pump runtime is stored in integer milliseconds.

The original logs have varying measurement precision.
Scaled integers do not imply improved sensor accuracy.

SQLite INTEGER is signed 64-bit. Counter values beyond
that range are preserved in decimal-text fields.
The parser must validate these fields before insertion.

Physically implausible measurements are preserved.
Data-quality classification is a separate operation.

## Timestamp handling

Original timestamp text is retained.

Local timestamps support historical queries.
UTC timestamps are populated only when justified.

Historical clock changes, daylight-saving transitions,
duplicate timestamps and out-of-order records must not
result in silent record loss.

The assumed local timezone is America/New_York,
subject to historical source evidence.

## Record identity

Source file ID and byte offset identify a record.
Timestamps are not unique record identifiers.

Source line numbers are retained for troubleshooting.

Malformed records are preserved as original bytes.

## Historical import

The importer will use bounded transactions and
resumable checkpoints.

Checkpoint updates and associated record inserts
must occur within the same transaction.

Source-file modification, truncation and replacement
must be detected before resuming an import.

Initially import completed historical daily files,
not files actively being written by acquisition.

Benchmark a single day and representative month
before attempting the complete historical import.

## Derived data

Future schema migrations will add:

- Counter segments and discontinuities.
- Individual completed pump events.
- Aggregate pump activity intervals.
- Equipment and maintenance history.
- Flow calibration history.
- Historical incidents and annotations.
- Alarm and sensor fault events.
- Hourly and daily statistics.
- Historical precipitation measurements.

Derived results must remain reproducible from
preserved raw records and documented assumptions.

## Counter reconstruction

Counter resets, restorations, rollover candidates
and out-of-order records require explicit handling.

Do not interpret restoration of a previous counter
as new pump activity.

Do not invent individual pump cycles from aggregate
counter increments spanning multiple cycles or gaps.

See historical-incidents.md for regression cases.

## Volume estimates

The original and replacement pumps are Zoeller M53.

Initial nominal discharge calibration:
34 US gallons per minute at 10 feet of lift.

Estimated gallons = runtime_ms * 34 / 60000.

This is an estimate, not measured discharge.
Suspected dry-running periods require separate
classification and must not be represented as
confirmed normal water discharge.

Calibration must eventually be configurable.

## Backup and recovery

Use SQLite's backup API or CLI .backup command
for consistent live database backups.

Do not independently copy a live database and
its WAL files as a general backup procedure.

The raw historical database can be rebuilt from
the original ASCII logs. Future annotations and
maintenance records require independent backups.

The full new SD card image backup remains pending.

## Current limitations

Schema version 1 does not yet enforce:

- Decimal-text overflow counter validity.
- Timestamp and timezone consistency.
- Sensor type consistency across related tables.
- Exclusive classification of each source record.
- Source-file content identity during resume.

These require parser/importer validation or later
schema constraints.

Import throughput and storage requirements have
not yet been benchmarked.
