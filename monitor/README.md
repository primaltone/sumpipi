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

## Water alarms and sensor quality

The water alarm and sensor quality engines maintain
independent state.

Default water alarm configuration:

- High water: 14 inches, six samples over five seconds.
- Critical water: 18 inches, three samples over two seconds.
- Recovery: 13.5 inches or below, eleven samples over ten seconds.
- Maximum confirmation sample gap: three seconds.
- Reminder interval: five minutes.

Default distance sensor quality configuration:

- Suspect measurement: water height of 32 inches or greater.
- Fault confirmation: six samples over five seconds.
- Recovery: eleven plausible samples over ten seconds.
- Reminder interval: five minutes.

The suspect threshold is provisional and configurable.
Sustained suspect measurements indicate a potential sensor
fault or possible flooding, not a confirmed safe water level.

Suspect measurements interrupt water alarm confirmation
and recovery but cannot clear an existing water alarm.

Plausible high-water measurements remain eligible for
water alarms during an active sensor fault.

Raw acquisition logs remain unchanged.

Historical replay may use adjusted sample-count and gap
requirements to accommodate older sampling intervals.

Configuration files:

- config/alarm.json
- config/sensor_quality.json

The engines currently maintain state and counters in memory.
Continuous monitoring, persistent event storage, stale-data
notifications and notification delivery are separate
integration steps.

Run regression tests from the repository root:

    python3 -m unittest discover -s monitor/tests -v
