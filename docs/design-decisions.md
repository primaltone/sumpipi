# Engineering Design Decisions

## Platform

- Retain Raspberry Pi 3 Model B hardware.
- Use 32-bit Raspberry Pi OS Trixie to reduce migration risk.
- Preserve the existing Arduino firmware for now.
- Preserve original SD cards and historical logs.
- A complete image backup of the new production card
  has been deferred by the project owner.

## Acquisition software

- Retain the C acquisition application and I2C protocol.
- Preserve event-driven pump runtime reporting.
- Leave periodic current polling disabled.
- Poll water height approximately once per second.
- Poll temperature and humidity every 60 seconds.
- Separate environmental sensor retries by at least
  five seconds.
- Use explicit integer types for protocol decoding.
- Use 64-bit lifetime counters.
- Use atomic replacement for live files and persistent counters.
- Bound interrupt processing and validate I2C responses.
- Require warning-free C builds.

The exact original rationale for disabling periodic current
polling is inferred from the source and presentation.

## Monitoring

- Separate Python monitoring from C acquisition.
- Do not allow the Python monitor to control the pump.
- Distinguish new measurements from duplicate file reads.
- Preserve raw sensor measurements.
- Require sustained readings before confirming alarms.
- Do not interpret unavailable sensor data as safe water levels.
- Treat extreme distance measurements as possible sensor
  faults or possible flooding requiring investigation.

## Historical analytics

- Use SQLite as the planned embedded database.
- Preserve original recorded counters.
- Reconstruct cumulative activity across counter resets.
- Distinguish counter resets, rollover and corrupt data.
- Do not fabricate missing activity.
- Make historical import resumable and repeatable.
- Benchmark before starting a full historical import.
- Keep measured runtime separate from estimated water volume.
- Account for changing sampling intervals and missing data.

## Pump calibration

Both the original and replacement pumps are Zoeller M53.

Initial calibration:
- Rated flow: 34 gallons per minute
- Vertical lift: 10 feet
- Calibration source: manufacturer rating

Estimated gallons = runtime seconds * 34 / 60.

This is an estimate, not a measured discharge rate.
Suspected dry-running periods require separate treatment.

## Networking

- Use Tailscale for private remote access.
- Avoid public router port forwarding.
- Avoid mandatory recurring subscription costs.
- Retain Apache during the transitional dashboard phase.

## Development and deployment

- Separate production and development Git worktrees.
- Preserve validated release candidates and rollback binaries.
- Test changes before deployment.
- Do not restore stale persistent counters during rollback.
- Maintain documentation alongside source code.
- Warn the project owner before lengthy operations.

## Naming

Official project name: SumpPi.
Technical identifier: sumppi.

Rename legacy hostnames, repository paths and service
identifiers through a controlled migration.

## Database foundation

Decision: use SQLite and Python's standard-library
sqlite3 interface.

Rationale: low resource requirements, no separate
database server, native command-line access and
suitability for the Raspberry Pi 3.

Decision: preserve raw historical records separately
from derived pump activity and statistical summaries.

Rationale: historical counter resets, restorations,
monitoring gaps and measurement anomalies require
reproducible and revisable interpretation.

Decision: use source file and byte offset as record
identity rather than unique timestamps.

Rationale: historical logs contain duplicate and
out-of-order timestamps.

Decision: store scaled integer measurements and
preserve counters exceeding signed 64-bit range
as validated decimal text.

Decision: use WAL, STRICT tables, foreign keys
and read-only query connections by default.

Decision: benchmark import performance and storage
before full historical ingestion.

Decision: retain ASCII acquisition logs indefinitely.

Decision: defer weather integration until the core
database, monitoring and dashboard are established.

Decision: retain existing alarm thresholds until
historical replay and false-alarm evaluation justify
changes.

## Historical parser

Decision: separate strict parsing from historical
record recovery and sensor-quality classification.

Decision: support legitimate early log format
variations without modifying original ASCII files.

Decision: use exact scaled integer conversions.

Decision: cache daily timezone offsets within
the validated 2017-2026 historical range.

Retain the original timestamp resolution algorithm
for transition days, unsupported dates and
regression testing.

Measured execution time reduction: 21.1 percent.

Decision: defer recovery of NULL-prefixed and
concatenated records until raw import provenance
and error preservation are established.

## Historical reconstruction validation

Date: 2026-12-01

Representative historical replay reproduced known
counter increments, long cycles and aggregate activity.

The April 2020 restoration was excluded from new
activity. The subsequent permanent reset was resolved
using explicit historical evidence.

Persist the resolution as configuration with exact
source identity and a SHA256 fingerprint.

Do not automatically repair malformed historical
records during the initial import.

Retain source order for counter reconstruction.
Use timestamps for presentation and time-based
analysis with appropriate uncertainty flags.

The initial historical counter baseline is not
an individual reconstructed pump event.
