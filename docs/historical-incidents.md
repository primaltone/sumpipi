# SumpPi Historical Incident Register

This document distinguishes recorded evidence,
owner recollection and engineering interpretation.

## April 25-26, 2018

Status: suspected stuck-ON float incident.

Recorded runtime increments:

- April 25: 1 hour 33 minutes 44 seconds.
- April 26: 4 hours 42 minutes 50 seconds,
  associated with two completed cycles.

Combined runtime approximately 6 hours 16 minutes.

Monitoring gaps prevent reliable reconstruction
of the complete water-level and motor behavior.

The identification as a stuck-ON float remains
unconfirmed.

Do not assume nominal discharge throughout these
exceptionally long runtime increments.

Reference: DB-001D diagnostic.

## June 17-18, 2019

Status: confirmed float obstruction incident.

Owner recalls wood obstructing the float switch.

Contemporaneous email dated June 18, 2019:

> When we were at lunch today, I checked Sumpipi's web page and saw that the water height was reading 16". This is odd, since from prior data, it is apparent that the float switch engages around 10.5".  It also struck me that the sump cycle count was not increasing. Surely the reading was bogus? Nope.  The water level was really 16", which was ridiculously high.  Much more and I would have been a sad panda.
>
> Sumpipi even sent me a text later in the day to warn me. Note that my threshold, I learned, is set WAY too high. I really need to drop it to around 12-13" after debouncing/filtering noise

Historical log findings:

- Elevated water was present on June 17.
- Longest qualifying interval above 14 inches:
  approximately 24 hours.
- Peak during sustained high water: 18.16 inches.
- Likely recovery cycle completed June 18
  at 12:59:44 PM.
- Recovery cycle runtime: 585.12 seconds.
- Nominal recovery discharge: 331.57 gallons.
- 242 completed cycles during the following hour.

The exact time of obstruction removal is inferred
from the recovery cycle and water-level changes.

Reference: DB-001E diagnostic and owner email.

Use this incident to validate high-water alarms,
early warning and prolonged-high-water escalation.

## April 12-13, 2020

Status: confirmed counter discontinuities.

The raw records contain temporary zero counters,
restoration of previous counters, out-of-order
timestamps and a subsequent reset.

Last observed original counter values:

- 67,307 completed cycles.
- 470,042.45 seconds accumulated runtime.

The original counters temporarily reappeared
after an earlier zero-counter observation.

A naive positive-delta algorithm would substantially
overcount historical pump activity.

The underlying reason for the resets is unknown.

Reference: DB-001C and DB-001D diagnostics.

## April 3-5, 2025

Status: confirmed unusually heavy pumping activity.

Daily summary increments:

- April 3: 2,270 cycles.
- April 4: 3,347 cycles.
- April 5 partial day: 993 cycles.

Combined: 6,610 cycles.

Estimated nominal discharge approximately
27,610 gallons.

Cause not yet established.

Evaluate historical precipitation and groundwater
response when weather integration is available.

Reference: DB-001B and DB-001C diagnostics.

## November 26-28, 2026

Status: confirmed suspect ultrasonic measurements.

Historical logs contain readings near the sensor's
maximum reported water height, including sustained
clusters.

These are suspected measurement faults, but the
physical cause has not been independently verified.

Extreme readings must not be silently interpreted
as safe conditions.

## Historical validation checkpoint

Original project presentation:

December 18, 2017 through February 4, 2019.

- 32,374 completed cycles.
- 225,610.67 seconds runtime.
- Approximately 62.67 runtime hours.
- Approximately 6.97 seconds per cycle.
- Approximately 127,846 gallons at 34 GPM.

Historical logs corroborate these counter values.

Use this checkpoint to validate reconstruction.

## Future incident tracking

The database and dashboard should support incident
annotations, maintenance records, evidence references
and direct navigation to relevant historical graphs.

Preserve the original diagnostic outputs separately
from these summarized engineering findings.

## November 27, 2026: Long cycle and sensor anomaly

A completed cycle reported at 11:45:14 increased
the cycle counter from 180131 to 180132.

Runtime increased by 132260 milliseconds.

The five immediately preceding water observations
were 33.14, 33.99, 33.99, 33.99 and 33.59 inches.

At the completed-cycle observation, the water
height returned to 7.62 inches.

Subsequent observations showed plausible refill
behavior, reaching 10.03 inches at 11:45:39.

Source:

    2026-11-27/sump_distance.txt
    Lines 8458 through 8468

This is a temporal association between an unusually
long recorded cycle and suspect water measurements.

It does not establish causation, actual flooding,
or the precise pump operating interval.

Future analytics should investigate similar events.
