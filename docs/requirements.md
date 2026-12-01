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

## Database and historical reconstruction additions

| ID | Requirement |
|---|---|
| HIST-013 | Detect restoration of previous counters |
| HIST-014 | Detect out-of-order timestamps |
| HIST-015 | Preserve original file record order |
| HIST-016 | Distinguish temporary and permanent resets |
| HIST-017 | Identify aggregate multi-cycle increments |
| HIST-018 | Track reconstruction uncertainty |
| HIST-019 | Support incident annotations and manual review |
| HIST-020 | Flag suspected dry-running periods |
| HIST-021 | Document June 2019 float obstruction |
| HIST-022 | Preserve contemporaneous incident evidence |

## Command-line access

| ID | Requirement |
|---|---|
| CLI-001 | Native SQLite command-line access |
| CLI-002 | Dedicated SumpPi query utility |
| CLI-003 | Read-only access by default |
| CLI-004 | Human-readable table output |
| CLI-005 | Legacy ASCII-compatible output |
| CLI-006 | CSV and JSON output |
| CLI-007 | Standard shell pipeline compatibility |
| CLI-008 | Date, threshold and duration filters |
| CLI-009 | Command-line and SQL documentation |
| CLI-010 | Preserve original ASCII log generation |

## Additional alarm evaluation

| ID | Requirement |
|---|---|
| ALARM-002 | Evaluate configurable early warning |
| ALARM-003 | Replay confirmed historical incidents |
| ALARM-004 | Evaluate high water without adequate drawdown |
| ALARM-005 | Evaluate historical false-alarm rates |
| ALARM-006 | Evaluate prolonged-high-water escalation |
| ALARM-007 | Notify on abnormal completed cycle duration |

These are proposed enhancements. Existing alarm
thresholds remain unchanged pending validation.

## Historical precipitation integration

| ID | Requirement |
|---|---|
| WX-001 | Import historical precipitation |
| WX-002 | Preserve weather source and station metadata |
| WX-003 | Overlay precipitation and pump activity |
| WX-004 | Calculate accumulated precipitation |
| WX-005 | Analyze groundwater response delay |
| WX-006 | Compare seasonal rainfall response |
| WX-007 | Correlate weather with historical incidents |
| WX-008 | Evaluate optional forecast-based pump demand |

Weather integration is a later-phase enhancement.
It must not delay core monitoring or notifications.
Forecast estimates are not safety alarms.

## Historical reconstruction and anomaly analysis

- HIST-023: Preserve initial recorded counter baselines
  separately from reconstructed individual events.
- HIST-024: Validate historical reset resolutions
  against source identity and record fingerprints.
- HIST-025: Preserve malformed original records.
- HIST-026: Record provenance for any recovered
  historical measurements.
- HIST-027: Correlate suspect water readings with
  unusually long recorded pump cycles.
- HIST-028: Analyze water observations surrounding
  completed pump cycles.
- HIST-029: Compare sensor anomaly frequency during
  inferred pump operation and inactivity.
- HIST-030: Distinguish temporal association from
  demonstrated causation.
