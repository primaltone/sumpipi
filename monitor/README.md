# SumpPi Monitor

Read-only monitoring and presentation layer for ardupi.

## Requirements

Python 3.10 or later. The live data reader uses only
the Python standard library.

## Read live statistics

Run from the repository root:

    python3 -m monitor.app.live_data

## Run tests

    python3 -m unittest discover -s monitor/tests -v

## Design

- No direct Arduino, GPIO or I2C access.
- No modification of acquisition files.
- Independent sensor freshness checks.
- Water freshness threshold: 10 seconds.
- Temperature/humidity freshness threshold: 180 seconds.
- Stale readings retain their last known values.
- Missing and invalid readings are not replaced with zero.
- Lifetime runtime is represented as a decimal string.
- Live timestamps are local time.
- File modification times determine freshness.
