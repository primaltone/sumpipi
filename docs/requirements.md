# SumpPi Modernization Requirements

## Operational monitoring

- Secure remote access while traveling.
- High-water and critical-water push notifications.
- Sensor fault, stale data and service failure detection.
- Alarm recovery and reminder notifications.
- Persistent alarm and sensor fault history.
- External heartbeat monitoring.
- Software-only suspected stuck-pump detection.

## Historical data

- Preserve original historical logs.
- Detect malformed and concatenated records.
- Detect counter resets and rollover.
- Reconstruct lifetime pump cycles and runtime.
- Preserve counter discontinuities and data quality indicators.
- Support resumable and repeatable historical imports.
- Identify unusually long pump cycles.
- Identify historical activation and shutoff water levels.
- Analyze water refill rates.
- Maintain equipment failure and maintenance history.

## Known historical incidents

1. A piece of wood obstructed the float switch.
   Water rose substantially before the obstruction was removed.
   The pump subsequently ran for minutes.

2. A previous pump float switch failed in the on position.
   The pump continued running after the water level dropped.

Identify both incidents in the historical data if possible.
Dates are currently unknown.

Use the second incident to investigate software-only
stuck-float detection without changing Arduino firmware.

Low water alone does not prove the motor is energized.

## Historical validation checkpoint

Original project presentation:

- Monitoring period: 2017-12-18 through 2019-02-04
- Reported monitoring days: 414
- Pump cycles: 32374
- Pump runtime: 62.7 hours
- Average cycle duration: approximately 7 seconds
- Average estimated gallons per cycle: approximately 4
- Total estimated gallons: 127846

Validate reconstructed historical statistics against this
checkpoint, allowing for rounding and date boundaries.

## Water volume analytics

- Use 34 GPM as the initial Zoeller M53 calibration.
- Calculate estimated gallons by selected timeframe.
- Calculate estimated lifetime gallons.
- Support historical pump calibration periods.
- Distinguish estimated discharge from measured runtime.
- Account for suspected dry-running incidents.

## Environmental analytics

- Temperature and humidity graphs.
- Daily, weekly, monthly and yearly statistics.
- Seasonal minimum, maximum, average and median.
- Year-over-year comparisons.
- Seasonal transitions and rates of change.
- Historical environmental extremes.
- Calculated dew point.
- Correlation with pump activity.
- Time-weighted averages and data coverage indicators.

## Dashboard

- Live water level and sensor status.
- Pump cycle and runtime statistics.
- Last completed pump cycle.
- Historical graphs with selectable timeframes.
- Alarm and sensor fault history.
- Configurable thresholds and pump calibration.
- Responsive desktop and mobile interface.

## Documentation

- Hardware and software architecture.
- Wiring and communication diagrams.
- Firmware and software module descriptions.
- Database schema and practical SQL examples.
- Tailscale, SQLite, Python and other technology guides.
- Installation, build and deployment instructions.
- Backup, recovery and troubleshooting procedures.
- Engineering design decisions.
- Project history.
- Consolidated technical reference manual.

## Project naming

Migrate legacy sumpipi identifiers to sumppi.
Use SumpPi for user-facing branding.

## Constraints

- Preserve existing working hardware.
- Defer Arduino firmware changes.
- Avoid mandatory recurring subscription costs.
- Minimize production interruptions.
- Benchmark lengthy operations before execution.
- Consider overnight execution for lengthy imports.
