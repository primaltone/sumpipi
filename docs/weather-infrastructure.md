# SumpPi Weather Infrastructure

## Release status

Initial deployment: December 1, 2026

Weather database release: 3867a39
Daily acquisition release: 99678b4

Regression validation: 132 tests passed.

## Architecture

Weather acquisition and storage are independent of
the real-time sump monitoring process.

Weather database:
    /home/pi/data/sumppi-weather.db

Database schema version: 1

Raw weather archives:
    /home/pi/weather/raw/

Acquisition journals:
    /home/pi/logs/weather/

Persistent acquisition health:
    /home/pi/weather/state/

## Historical daily observations

Provider: NOAA NCEI Daily Summaries
Station: USW00093820
Location: Lexington Blue Grass Airport

Initial coverage:
    2017-12-01 through 2026-11-22

Initial observations: 3279

Measurements:
- Precipitation
- Minimum and maximum temperature
- Snowfall
- Snow depth
- NOAA measurement attributes and trace indicators

The daily importer normalizes measurements into
metric units while preserving original source data.

Missing measurements are not interpreted as zero.

Observation revisions are inserted only when
normalized measurements or attributes change.

Original and corrected observations remain available
for provenance and historical analysis.

## Historical hourly observations

Provider: NOAA legacy Global Hourly
Station: 72422093820

Initial coverage:
    December 2017 through August 25, 2025

Imported hourly observations: 109363
Imported precipitation records: 91054

The legacy hourly dataset does not provide complete
coverage through the present.

Migration to NOAA GHCN Hourly remains outstanding.

Hourly precipitation analytical views distinguish
available, missing and ambiguous hourly buckets.

Hourly bucket coverage does not necessarily imply
continuous measurement interval coverage.

## NWS forecast acquisition

Provider: National Weather Service
Grid: LMK/91,71
Reference location: Lexington Blue Grass Airport

The grid location is provisional and may be updated
to represent the actual monitored property.

Forecast acquisition preserves:
- Original compressed JSON
- SHA-256 fingerprints
- Forecast issue timestamps
- Retrieval timestamps
- Validity intervals
- Quantitative precipitation forecasts
- Additional forecast variables

Repeated retrievals of identical forecasts do not
create unnecessary forecast revisions.

Quantitative precipitation forecasts represent
liquid-equivalent precipitation, not necessarily rain.

## Scheduled services

All schedules use Eastern local time.

| Service | Schedule |
|---|---|
| sumppi-weather-forecast | Hourly |
| sumppi-weather-ingest | Hourly at minute 05 |
| sumppi-weather-daily | Daily at 03:15 |

Each service executes from a pinned Git worktree.

Runtime directories:

    /home/pi/source/sumppi-weather-runtime
    /home/pi/source/sumppi-weather-db-runtime
    /home/pi/source/sumppi-weather-daily-runtime

The daily acquisition requests the previous 30
completed calendar days.

The daily service uses an advisory execution lock.

## Health and notifications

Forecast and daily acquisition maintain independent
persistent health state.

Notification policy:
- Notify after three consecutive failed attempts.
- Suppress repeated outage notifications.
- Notify when acquisition recovers.

Notifications currently use the development channel.

Successful acquisition with missing recent NOAA
observations is not classified as an outage.

As of initial deployment, NOAA daily observations
were delayed by eight completed calendar days.

Notification acceptance by the server does not
guarantee delivery to the phone.

Forecast database ingestion failures are currently
reported through the systemd journal.

## Operational diagnostics

List weather timers:

    systemctl list-timers 'sumppi-weather-*' --all

Inspect daily acquisition:

    journalctl -u sumppi-weather-daily.service -n 50

Inspect forecast acquisition:

    journalctl -u sumppi-weather-forecast.service -n 50

Inspect forecast ingestion:

    journalctl -u sumppi-weather-ingest.service -n 50

Inspect daily health:

    python3 -m json.tool ~/weather/state/daily.json

Inspect forecast health:

    python3 -m json.tool ~/weather/state/forecast.json

Check database integrity:

    sqlite3 -readonly ~/data/sumppi-weather.db \
        'PRAGMA integrity_check;'

## Known limitations and future development

- First automatic timer executions require verification.
- Recent hourly historical coverage is incomplete.
- Near-real-time precipitation acquisition is pending.
- Daily refresh does not automatically backfill gaps
  older than the rolling 30-day request window.
- Chronological replay of older archives requires
  additional revision-ordering safeguards.
- External service termination may bypass normal
  acquisition failure accounting.
- Notification delivery is not exactly-once.
- Forecast ingestion does not yet have independent
  ntfy failure notifications.
- Forecast ingestion currently rescans its archive
  and acquisition journal.
- Daily acquisition events remain in a JSONL journal.
- Forecast accuracy has not yet been evaluated.
- Pump activity prediction has not been implemented.
- Precipitation estimates are not property-level
  measurements.
- Weather forecasts must never suppress actual
  sump alarms.

## Planned analytical integration

Historical precipitation will be correlated with
reconstructed pump activity.

Potential model inputs include:
- Recent pump activity
- Antecedent precipitation
- Seasonal effects
- Groundwater response lag
- Quantitative precipitation forecasts

Predictive models will require chronological
validation, coverage assessment and uncertainty
estimation before operational use.

Weather predictions are informational and do not
replace real-time water level monitoring.
