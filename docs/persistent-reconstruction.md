# Persistent Pump Activity Reconstruction

## Algorithm version

1.2.0

## Purpose

Convert cumulative pump counters into documented pump
activity while preserving original measurements and
historical counter discontinuities.

## Architecture

- counters.py: classify adjacent counter observations
- reconstruction.py: stateful counter reconstruction
- activity_writer.py: persist reconstruction results
- resolutions.py: verify and apply historical resolutions
- monitor/config/counter_resolutions.json: documented decisions

## Persistence

Each reconstruction creates an independent run.

Derived records are stored in:

- reconstruction_runs
- counter_segments
- counter_discontinuities
- pump_activity
- counter_resolutions
- applied_counter_resolutions

Queries must select a specific reconstruction run.
Summing activity across independent runs would double
count historical pump activity.

Unchanged counters do not create activity records.

The first observed cumulative counter is a baseline,
not a newly observed pump event.

## Counter resets

A reset to zero begins a pending counter segment.

Subsequent activity is provisional until the reset
is resolved or otherwise reviewed.

An exact restoration of previous counters without
intervening activity is recognized as a restoration
candidate, not new pump activity.

Unexpected counter changes suspend reconstruction
rather than silently inventing activity.

## Evidence-backed resolutions

The documented April 13, 2020 permanent reset is
verified using the original source location, timestamp,
SHA256 record fingerprint and both counter pairs.

The decision and its supporting evidence are persisted.
Each application is associated with its reconstruction run.

Evidence mismatches abort the reconstruction transaction.

## Actual historical validation

Validation period: April 11-14, 2020.

- Original measurements: 51,817
- Rejected records: 0
- Reconstructed activity records: 278
- Counter segments: 4
- Counter discontinuities: 3
- Applied permanent reset resolutions: 1
- Accepted cycles: 422
- Accepted runtime: 3,618,260 milliseconds
- Provisional cycles: 0
- Provisional runtime: 0

Before the permanent reset:

- Cycles: 176
- Runtime: 2,106.90 seconds

After the permanent reset:

- Cycles: 246
- Runtime: 1,511.36 seconds

The temporary restoration of 67,131 cumulative cycles
did not introduce artificial pump activity.

All eight historical validation checks passed.

## Performance observations

On the Raspberry Pi 3 Model B:

- Import wall time: 12.337 seconds
- Reconstruction time: 8.774 seconds
- Validation directory storage: approximately 6.7 MiB

These are small historical validation results, not
full-archive performance benchmarks.

## Estimated water discharge

Nominal Zoeller M53 flow rate: 34 US gallons per minute.

Estimated discharge is calculated from runtime:

    gallons = runtime_seconds / 60 * flow_gpm

Flow is not directly measured. Abnormal operation,
dry running and changing hydraulic conditions may
invalidate the nominal estimate.

## Limitations

- Reconstruction currently uses one transaction per run.
- Reconstruction is not yet resumable.
- Only completed historical source files are processed.
- Missing calendar dates require additional gap handling.
- Activity spanning missing observations has uncertain timing.
- Daily attribution currently uses recorded completion dates.
- Unresolved counter changes require manual investigation.
- Resolution supersession is not yet implemented.
- Full archive reconstruction remains pending.
- Documented lifetime activity may exclude activity lost
  during historical monitoring outages and counter resets.


## Reconstruction optimization

Algorithm version 1.2.0 introduces a conservative
fast path for unchanged counter observations.

Counter validation and immediate predecessor tracking
are preserved. Explicit historical resolutions always
use the complete reconstruction state machine.

The reference implementation remains available
by passing fast_path=False to reconstruct_database().

Historical validation:

| Dataset | Reference | Optimized |
| --- | ---: | ---: |
| April 2020, 51,817 observations | 7.820s | 4.719s |
| Representative, 465,854 observations | 71.844s | 44.825s |

All persistent activity records, segment boundaries,
discontinuities, applied resolutions and reconstruction
totals matched.

The representative benchmark contains intentionally
nonconsecutive dates. Its activity totals are not
authoritative historical statistics.

The optimized path is enabled by default.

Further conversion optimization is not a priority.
Correctness, maintainability, unattended execution
and useful historical analytics take precedence.

## Import performance

Representative historical import benchmark:

- Physical records: 696,202
- Valid records: 696,191
- Rejected records: 11
- Source data: 49.65 MiB
- SQLite storage: 86.56 MiB
- Elapsed time: approximately 147 seconds

The selected full-import batch size is 20,000 records.
The CLI default remains unchanged.

Full archive estimates:

- Approximately 94 million measurements
- Approximately 11.44 GiB raw SQLite storage
- Import planning budget: 6-8 hours

These estimates exclude future analytics indexes
and derived tables.
