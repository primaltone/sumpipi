# SumpPi Command-Line Access

## Purpose

Preserve the convenience of investigating historical
ASCII logs using grep, while providing structured
queries and additional statistical capabilities.

## Native SQLite shell

Open the development database read-only:

    sqlite3 -readonly ~/data/sumppi-dev.db

Useful shell commands:

    .tables
    .schema
    .schema water_samples
    .headers on
    .mode column
    .help
    .quit

SQL statements normally end with a semicolon.
SQLite shell commands begin with a period.

See sql-reference.md for query examples.

## Planned SumpPi utility

The following commands are proposed, not implemented:

    sumppi status
    sumppi water --today
    sumppi water --date 2019-06-18 --min 14
    sumppi cycles --today
    sumppi cycles --longest 20
    sumppi cycles --min-duration 60
    sumppi cycles --last 1
    sumppi environment --today
    sumppi stats --year 2025
    sumppi resets
    sumppi faults
    sumppi alarms
    sumppi incidents
    sumppi incidents --year 2019
    sumppi sql
    sumppi --help

## Output formats

Planned formats:

- Human-readable tables.
- Legacy ASCII-compatible output.
- CSV.
- JSON.

Output should support shell pipelines, redirection,
grep, awk and other standard Linux utilities.

Diagnostics should go to stderr when appropriate.

Historical query commands should default to
read-only database connections.

## Original logs

Existing ASCII logs will remain available.

The database supplements rather than replaces
the production acquisition log files.
