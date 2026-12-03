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

## NOAA observed hourly weather (GHCNh)

The station-year feed uses Lexington Blue Grass Airport (`USW00093820`).
`python3 -m monitor.weather.ghcnh --database PATH --raw-root PATH --year 2025 --year 2026`
refreshes the named years. Without explicit years it refreshes the current
year and, during January, checks the previous year for late data. The proposed
hourly timer is separate from the daily observation and forecast services.
For testing, pass a copy of the weather database and a dedicated raw directory.

The importer archives each distinct complete download as a gzip file named
with its SHA-256 digest and retains source metadata. A conditional request is
sent only when its validator matches the active database revision. Imports
replace only the prior GHCNh rows for the same station-year in one transaction.
Legacy, daily, and forecast tables retain their existing records and contracts.

Weather history accepts an opt-in `resolution=1h` with offset-aware start and
end timestamps. The previous date-only request still returns daily values.
Hourly precipitation uses explicit routine METAR observations. New-source
accumulations require consecutive hourly routine reports. Intermediate reports,
unsupported accumulation types, and suspect precipitation are left as gaps.
Trace reports and measured zeros remain distinguishable. Unflagged NOAA METAR
observations are labelled as such in chart details. There is no conversion
from daily totals or forecasts into historical hourly observations.
