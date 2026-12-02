# Environmental sensor data quality

## Observed issue

During dashboard testing on December 1, 2026, the
owner identified numerous zero temperature and humidity
measurements in historical environmental charts.

These are suspected sensor or communication errors.
The exact cause and affected historical periods have
not yet been established.

## Requirements

- Preserve original measurements and source provenance.
- Investigate simultaneous zero temperature and humidity.
- Investigate isolated zeros and consecutive zero sequences.
- Distinguish suspect measurements from confirmed errors.
- Support valid, suspect and all measurement filters.
- Exclude confirmed errors from default analytical statistics.
- Apply quality rules before persistent summary generation.
- Preserve missing-data gaps without artificial interpolation.
- Track fault frequency, duration and recovery.
- Version classification rules for reproducibility.

Do not automatically classify every zero temperature
or humidity measurement as erroneous without validation.

## Status

Deferred pending historical environmental data analysis.
No filtering or modification of raw observations has
been performed.
