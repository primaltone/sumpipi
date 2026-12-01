# SumpPi Weather Acquisition

## Purpose

Acquire historical weather observations and archive
NWS quantitative forecasts for future correlation
with sump pump activity.

## Forecast acquisition

- Provider: National Weather Service
- Initial grid: LMK/91,71
- Reference location: Blue Grass Airport
- Acquisition interval: hourly
- Scheduler: persistent systemd timer
- Dependencies: Python standard library
- Maximum response size: 5 MiB
- Maximum forecast age: 12 hours

## Storage

Raw forecasts:
~/weather/raw/nws-forecasts/archive/YYYY/MM/

Acquisition state:
~/weather/state/forecast.json

Acquisition journal:
~/logs/weather/forecast.jsonl

Forecasts are compressed using gzip and deduplicated
using the SHA-256 hash of the original response.

Issuance and retrieval timestamps are preserved
independently. Duplicate acquisitions are journaled.

## Validation

Quantitative precipitation is stored in native
millimeters and original validity intervals.

Invalid durations, overlapping intervals, invalid
precipitation values and entirely missing
precipitation series are rejected.

Partial coverage and missing values are recorded.
Missing precipitation is never interpreted as zero.

Individual forecast variables may have different
validity periods.

## Notifications

Three consecutive acquisition failures trigger
a development-channel ntfy notification.

Repeated notifications are suppressed after
successful server acceptance.

Failed notification delivery is retried on
subsequent applicable acquisitions.

Recovery from a reported outage triggers
a recovery notification.

## Testing

Run from the repository root:

python3 -m unittest \
    monitor.weather.test_integration \
    monitor.weather.test_forecast \
    monitor.weather.test_intervals \
    monitor.weather.test_health \
    monitor.notifications.test_ntfy -v

Initial release validation: 62 passing tests.

## Operational commands

systemctl list-timers sumppi-weather-forecast.timer
systemctl status sumppi-weather-forecast.service
journalctl -u sumppi-weather-forecast.service

## Known limitations

- Airport grid is provisional.
- External process termination is not counted reliably.
- Coverage is measured within each returned series.
- Future prediction-window coverage needs validation.
- Non-precipitation variables require normalization.
- Actual phone delivery is not guaranteed by HTTP acceptance.
- Notification delivery is not exactly-once across crashes.
- Recent GHCNh hourly historical acquisition is deferred.
- Weather forecasts are advisory, not sump safety alarms.

## Isolation

Weather acquisition does not access the Arduino,
production sump database or public dashboard.
