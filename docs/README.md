# SumpPi Documentation

SumpPi is a Raspberry Pi and Arduino based sump pump,
groundwater and basement environmental monitoring system.

Monitoring began on December 18, 2017.
The modernization project began in November 2026.

## Current documentation

- [Dashboard](dashboard.md)
- [Engineering design decisions](design-decisions.md)
- [Project requirements](requirements.md)
- [Python monitoring software](../monitor/README.md)

## Planned documentation

- System architecture
- Hardware components and wiring
- Arduino firmware
- Raspberry Pi acquisition software
- I2C communications protocol
- Database architecture and SQL reference
- Historical data processing
- Alarm and notification design
- Tailscale networking and security
- Build, test and deployment procedures
- Backup and disaster recovery
- Troubleshooting
- Project history and equipment failures

Documentation should distinguish verified behavior,
inferred original design intent and planned functionality.

The official project name is SumpPi.
The preferred technical identifier is sumppi.
Use sumppi for the repository and host names. Development checkouts use the sumppi-dev path.

## Database and historical analysis

- [Database architecture](database.md)
- [Command-line access](command-line.md)
- [SQL reference](sql-reference.md)
- [Historical incident register](historical-incidents.md)

- [Historical record parser](historical-parser.md)

## Counter reconstruction

- [Historical counter reconstruction](counter-reconstruction.md)
