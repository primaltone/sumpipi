# SumpPi Web Dashboard

## Implementation

The current dashboard is a transitional PHP application
served by Apache on the Raspberry Pi.

Repository source:
    monitor/web/index.php

Deployed source:
    /var/www/html/index.php

The dashboard uses HTML, CSS and JavaScript.
It requires no external JavaScript libraries.

The browser retrieves JSON from index.php?data=1
approximately every two seconds.

## Live data sources

- /var/www/html/rt_stats/sump_info.txt
- /var/www/html/rt_stats/temp_humidity.txt

Water data becomes stale after 10 seconds.
Environmental data becomes stale after 180 seconds.

The C acquisition application replaces these files atomically.

## Current features

- Graphical sump pit water level
- Water height and threshold indicators
- Lifetime recorded pump cycles
- Lifetime recorded pump runtime
- Average pump cycle duration
- Last completed pump cycle
- Last cycle duration and estimated discharge volume
- Basement temperature and relative humidity
- Sensor freshness and connection status
- Responsive desktop and mobile layout

## Water level configuration

- Pit depth: approximately 21 inches
- High-water threshold: 14 inches
- Critical threshold: 18 inches
- Suspect water measurement: 32 inches or higher

Dashboard indicators reflect raw measurements.
They are not confirmed alarm events.

## Last completed pump cycle

The Arduino reports completed motor events.
The dashboard searches backward through recent distance
logs to identify the latest increment in the cycle counter.

Cycle duration is calculated from the difference between
consecutive cumulative runtime values.

Estimated gallons = runtime seconds * 34 / 60.

The search is limited to seven daily logs and
16 MiB per daily file.

Results are cached for up to 300 seconds.
A changed runtime or cycle counter invalidates the cache.

Cache directory:
    /var/cache/sumppi

Cache owner:
    www-data:www-data

Cache directory permissions:
    0750

## Temporary filesystem access

Apache requires traversal permission through /home/pi
to read historical distance logs.

The following ACL was installed:

    sudo setfacl -m u:www-data:--x /home/pi

This does not grant directory listing or write access.
It does permit access to known descendant paths where
existing permissions allow access.

Remove this ACL when direct Apache access to historical
logs is no longer required:

    sudo setfacl -x u:www-data /home/pi

## Deployment

Validate PHP syntax before deployment:

    php -l monitor/web/index.php

Back up the deployed dashboard before replacing it.
Install the replacement atomically.

Validate the JSON endpoint:

    curl -fsS 'http://localhost/?data=1'

An Apache restart is not normally required.

## Known limitations

- Historical graphs are not implemented.
- Recorded lifetime counters may exclude historical resets.
- Estimated discharge is not directly measured.
- Alarm thresholds are currently duplicated in PHP/JavaScript
  and Python configuration.
- The last-cycle search has a bounded historical window.
- Counter discontinuities may prevent cycle reconstruction.
- Runtime differences have centisecond resolution.
- Notification delivery is not implemented.

## Future architecture

Replace direct log searches with SQLite queries through
a Python REST API.

Centralize configuration and alarm state.
Add historical graphs and configuration controls.
Remove unnecessary Apache filesystem permissions.
