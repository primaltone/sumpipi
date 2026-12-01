# SumpPi Historical Record Parser

## Implementation

Source:
    monitor/db/parser.py

Tests:
    monitor/db/test_parser.py

The parser converts original ASCII records into
structured measurements independently of SQLite.

The importer will provide source file identity,
byte offsets and source line numbers.

## Supported historical formats

- Water height with or without an inches quote.
- Single or multiple spaces between fields.
- Integer and decimal measurements.
- LF and CRLF line endings.
- Explicit UTC timestamps.
- Unmarked local timestamps.

Numeric conversion uses exact scaled integers,
not floating-point arithmetic.

Unsigned 64-bit counters exceeding SQLite's
signed integer range are preserved as decimal text.

Measurements exceeding supported precision are
rejected rather than silently rounded.

Physically suspect measurements are preserved.

## Timestamp handling

Unmarked timestamps are assumed to represent
America/New_York local time.

Explicit UTC timestamps are normalized to local
time while retaining the original timestamp text.

Ambiguous daylight-saving timestamps retain
their local value without an assigned UTC value.

Nonexistent local timestamps are flagged.

Duplicate and out-of-order timestamps are
preserved rather than discarded.

Historical clock accuracy is not independently
established by successful timestamp parsing.

## Timestamp optimization

The original full-resolution algorithm remains
available as resolve_timestamp().

The optimized parse_timestamp() caches daily
timezone offsets for the validated historical
range of 2017 through 2026.

The cache holds at most 32 calendar days.

Transition days, explicit UTC timestamps and
dates outside the validated range use the
original resolution algorithm.

This optimization is specific to the tested
timezone and historical period.

## Historical validation

DB-003B processed 689,662 physical lines from
40 historical files spanning 2017 through 2026.

Initial results:

- Valid: 689,390
- Rejected: 272
- Throughput: approximately 7,480 records/second

DB-003C added support for early water records
without an inches quotation mark.

All 262 affected records were successfully parsed.

Updated representative dataset results:

- Valid: 689,652
- Rejected: 10
- Parse success: approximately 99.99855 percent

This is representative validation, not a complete
scan of all historical logs.

## Known malformed records

February 4, 2019:

Five environmental records contain leading
NULL bytes followed by valid-looking measurements.

April 5, 2025:

Two water records and two environmental records
contain leading NULL bytes.

The water and environmental corruption occurs
at matching timestamps:

- 10:26:18
- 10:43:11

A common software or system-level event is
suspected. The root cause is not confirmed.

November 30, 2026:

Water source line 10532 contains a 23,950-byte
concatenated record spanning 17:18:04 through
17:22:56.

This is associated with the known migration
buffer-size defect.

The original record contains truncated cycle
counters and missing record delimiters.

Recovery must preserve original bytes and
explicitly identify recovered measurements.

Do not silently replace corrupted counters
with inferred values.

## Early UTC timestamp convention

December 19, 2017 environmental log:

- Lines 1 through 974 explicitly use UTC.
- First timestamp: 00:00:00 UTC.
- Last explicit UTC timestamp: 02:00:02 UTC.
- Line 975 returns to an unmarked 00:00:00.

This suggests an early logging or timezone
configuration change.

The accuracy of the original clock and labels
has not been independently established.

## Performance benchmark

DB-003D:

- Timestamp equivalence checks: 93,408.
- Historical physical lines compared: 105,487.
- Original parser: 16.452 seconds.
- Optimized parser: 12.980 seconds.
- Original throughput: 6,412 records/second.
- Optimized throughput: 8,127 records/second.
- Execution time reduction: 21.1 percent.
- Speedup: approximately 1.27x.
- Daily cache hits: 104,508.
- Daily cache misses: 4.

Both implementations produced identical
parsed results and SHA256 result digests.

Benchmark includes result hashing overhead.
SQLite insertion performance is not measured.

## Deferred recovery

The primary parser remains strict.

Malformed records will be retained in the
import_errors table as original bytes.

A separate recovery mechanism may recover
valid measurements from NULL-prefixed or
concatenated records.

Recovered data must retain provenance and
must not silently overwrite original evidence.

The original ASCII logs remain unchanged.
