# Historical counter reconstruction

## Purpose

Reconstruct pump activity from cumulative cycle and
runtime counters without double-counting restored
values or inventing individual pump events.

## Principles

- Preserve original observations and source order.
- Treat the first observation as a baseline.
- Retain duplicate and out-of-order timestamps.
- Distinguish individual cycles from aggregate activity.
- Preserve monitoring gaps and uncertainty.
- Identify resets, restorations and inconsistent counters.
- Suspend uncertain reconstruction when necessary.
- Require explicit evidence for permanent reset resolution.
- Keep nominal discharge separate from measured runtime.

## Database

Schema version 2 introduces derived activity and
counter reconstruction infrastructure.

Original raw observations remain authoritative.

Derived activity must be reproducible from the raw
observations, reconstruction implementation and
applicable historical resolutions.

## Historical validation

Representative replay completed December 1, 2026.

| Period | Cycles | Runtime seconds |
| --- | ---: | ---: |
| 2017-12-18 through 2017-12-19 | 0 | 0 |
| 2018-04-25 through 2018-04-27 | 91 | 23825.95 |
| 2019-02-04 | 0 | 0 |
| 2019-06-17 through 2019-06-19 | 999 | 10132.48 |
| 2020-04-11 through 2020-04-14 | 422 | 3618.26 |
| 2025-04-03 through 2025-04-05 | 8154 | 59924.27 |
| 2026-11-26 through 2026-11-30 | 181 | 1413.20 |

Replay elapsed time: 82.233 seconds.

Three malformed physical records were rejected.
No selected period ended with suspended reconstruction.

Each period establishes an independent baseline.
These totals are not lifetime statistics.

## April 2020 counter discontinuities

On April 12, a zero-counter sequence was appended
after observations containing 67131 cycles and
467935550 milliseconds of runtime.

The zero-counter sequence has earlier timestamps
than the preceding records.

The original counters were restored on April 13.

Restoration must not count as new pump activity.

The counters subsequently reached 67307 cycles and
470042450 milliseconds before another reset to zero.

The second reset is supported as permanent by
subsequent historical progression.

Its exact source identity is recorded in:

    monitor/config/counter_resolutions.json

The configuration is evidence for future importer
integration. It is not yet automatically applied
by a persistent historical importer.

The four-day replay reconstructed 422 cycles and
3618260 milliseconds of runtime.

## Historical record corruption

### April 5, 2025

Two records contain leading NULL bytes followed by
otherwise recognizable measurements.

- Line 7685, offset 662670, length 432 bytes.
- Line 7763, offset 669735, length 347 bytes.

Both contain timestamps earlier than the preceding
valid records.

Neither introduces a new pump counter increment.

The actual cause is unknown.

Preserve these records as import errors.

### November 30, 2026

Line 10532, offset 926176, contains 23950 bytes
and 292 structurally parseable concatenated records.

The affected timestamps range from 17:18:04
through 17:22:56.

The migration-related buffer defect truncated
cycle counters and omitted newline separators.

The surrounding valid observations contain
180301 cycles and 1180731960 milliseconds.

Do not interpret truncated counters as resets.

Potential recovery of water measurements is deferred.
Any future recovery must retain original bytes,
source offsets, repair provenance and uncertainty.

## Initial baseline

The first historical observation on December 18,
2017 contains two cycles and 7230 milliseconds.

Retain these as initial recorded activity without
inventing individual pump events.

Lifetime statistics must explicitly distinguish
initial baseline activity from reconstructed increments.

## Volume estimates

Use the nominal Zoeller M53 flow rate of 34 GPM
unless an applicable calibration specifies otherwise.

Estimated volume is not measured discharge.

Long cycles, dry-running candidates and uncertain
equipment conditions require appropriate qualification.

## Remaining work

- Persistent resolution validation and application.
- Resumable historical importer.
- Transactional reconstruction checkpoints.
- Full archive validation.
- Import performance and storage benchmarks.
- Historical repair provenance.
- Derived activity reconciliation.
