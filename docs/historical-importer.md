# Historical Data Importer

## Purpose

Import original SumpPi ASCII sensor logs into SQLite
without modifying or deleting the original source files.

## Architecture

- discovery.py: historical source discovery
- sources.py: source registration and SHA256 fingerprints
- parser.py: exact measurement and timestamp parsing
- batches.py: transactional measurement insertion
- importer.py: resumable source import
- import_cli.py: command-line orchestration
- monitor/bin/sumppi-import: user-level command wrapper

## Usage

Preview the complete historical archive:

    sumppi-import --dry-run

Preview a particular year:

    sumppi-import --first-date 2019-01-01 \
        --last-date 2019-12-31 --dry-run

Import selected water measurements:

    sumppi-import --first-date 2020-04-11 \
        --last-date 2020-04-14 --sensor water

Verify previously completed sources:

    sumppi-import --verify-complete

Display available options:

    sumppi-import --help

The current wrapper references the development worktree.
It will be updated during formal deployment and renaming.

## Data preservation

Original ASCII logs remain authoritative source evidence.

Measurements retain their original source file identity,
physical line number, byte offset and timestamp.

Malformed records are retained in import_errors.
Duplicate timestamps are not automatically discarded.

Current-day files are excluded by default because they
may still be receiving measurements.

## Transactions and recovery

Measurements and source checkpoints are committed
together in transactional batches.

An interrupted import resumes from its last committed
checkpoint rather than starting from the beginning.

An advisory lock prevents simultaneous importer
processes from targeting the same database.

SIGINT and SIGTERM request orderly termination.
SIGKILL recovery was verified using synthetic data.

Both interruption tests recovered all 10,000 physical
records, including 100 intentionally malformed records,
without lost or duplicated source offsets.

Physical SD card power-loss durability remains untested.

## Source integrity

Source metadata and SHA256 fingerprints are used to
detect historical source modifications.

Previously completed files are normally skipped.
Use --verify-complete to recheck their fingerprints.

Changed sources require investigation rather than
automatic destructive replacement.

## Development database

    ~/data/sumppi-dev.db

The historical importer is independent of the production
C acquisition service and Arduino firmware.

## Known limitations

- Full historical archive import remains pending.
- Performance and storage estimates require benchmarking.
- Malformed historical record recovery remains pending.
- Live ingestion of actively growing logs is a separate task.
- Original logs must remain available for evidence verification.
