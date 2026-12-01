"""Read-only continuous monitoring without notification delivery."""

import argparse
import json
import math
import signal
import time

from collections import Counter
from datetime import datetime
from pathlib import Path

from .live_data import (
    DEFAULT_LIVE_DIR,
    read_live_data,
)

from .alarm_engine import (
    AlarmEngine,
    load_config,
)

from .sensor_quality import (
    SensorQualityEngine,
    load_quality_config,
)


def emit(event, **fields):
    record = {
        "timestamp": datetime.now().astimezone().isoformat(),
        "event": event,
        **fields,
    }

    print(
        json.dumps(record, allow_nan=False),
        flush=True,
    )


class SampleTracker:
    """Identify distinct observations independently of wall time."""

    def __init__(self):
        self.identity = None
        self.sequence = 0
        self.last_change = None

    def observe(self, sensor, now):
        identity = sensor["sample_identity"]

        changed = (
            identity is not None
            and identity != self.identity
        )

        if changed:
            self.identity = identity
            self.sequence += 1
            self.last_change = now

        unchanged_seconds = (
            now - self.last_change
            if self.last_change is not None
            else None
        )

        status = sensor["status"]

        if (
            status == "ok"
            and unchanged_seconds is not None
            and unchanged_seconds > sensor["max_age_seconds"]
        ):
            status = "stale_monotonic"

        return changed, status


class DryRunMonitor:

    def __init__(self, directory, summary_interval):
        self.directory = directory
        self.summary_interval = summary_interval

        self.alarm = AlarmEngine(load_config())
        self.quality = SensorQualityEngine(
            load_quality_config()
        )

        if (
            self.quality.config.suspect_water_height_in
            <= self.alarm.config.critical_water_in
        ):
            raise ValueError(
                "Suspect threshold must exceed critical threshold"
            )

        self.trackers = {
            "sump": SampleTracker(),
            "environment": SampleTracker(),
        }

        self.statuses = {}
        self.counts = Counter()

        self.minimum = None
        self.maximum = None
        self.last_data = None

        self.started = time.monotonic()
        self.last_summary = self.started

    def observe(self):
        data = read_live_data(self.directory)
        now = time.monotonic()

        self.last_data = data
        self.counts["observations"] += 1

        observations = {}

        for name, tracker in self.trackers.items():
            sensor = data[name]

            changed, status = tracker.observe(
                sensor, now
            )

            observations[name] = (changed, status)

            if changed:
                self.counts[f"{name}_samples"] += 1

            previous = self.statuses.get(name)

            if status != previous:
                emit(
                    "sensor_status_change",
                    sensor=name,
                    previous=previous,
                    status=status,
                    age_seconds=sensor["age_seconds"],
                    error=sensor["error"],
                )

                self.statuses[name] = status

        changed, status = observations["sump"]
        sensor = data["sump"]
        sample = sensor["data"]

        if status != "ok":
            self.quality.evaluate(
                sample_id=None,
                water_height_in=None,
                fresh=False,
                now=now,
            )

            self.alarm.evaluate(
                sample_id=None,
                water_height_in=None,
                fresh=False,
                now=now,
            )

        elif changed and sample is not None:
            self.process_sample(sample, now)

        if now - self.last_summary >= self.summary_interval:
            self.summary(now)

    def process_sample(self, sample, now):
        height = sample["water_height_in"]
        sample_id = self.trackers["sump"].sequence

        result = self.quality.evaluate(
            sample_id=sample_id,
            water_height_in=height,
            fresh=True,
            now=now,
        )

        if result.quality == "suspect":
            self.counts["suspect_samples"] += 1

            emit(
                "suspect_measurement",
                sample_id=sample_id,
                measurement=sample,
                fault_active=result.fault_active,
            )

        if result.usable_for_alarm:
            self.counts["plausible_samples"] += 1

            self.minimum = (
                height if self.minimum is None
                else min(self.minimum, height)
            )

            self.maximum = (
                height if self.maximum is None
                else max(self.maximum, height)
            )

        if result.event:
            self.counts[result.event] += 1

            emit(
                result.event,
                measurement=sample,
                fault_active=result.fault_active,
                fault_count=result.fault_count,
                fault_duration_seconds=(
                    result.fault_duration_seconds
                ),
            )

        event = self.alarm.evaluate(
            sample_id=sample_id,
            water_height_in=height,
            fresh=result.usable_for_alarm,
            now=now,
        )

        if event:
            self.counts[event.kind] += 1

            emit(
                event.kind,
                measurement=sample,
                alarm_state=self.alarm.state.value,
                sensor_fault_active=(
                    self.quality.fault_active
                ),
            )

    def summary(self, now):
        emit(
            "health_summary",
            uptime_seconds=round(now - self.started, 3),
            interval_seconds=round(
                now - self.last_summary, 3
            ),
            counts=dict(self.counts),
            minimum_plausible_water_in=self.minimum,
            maximum_plausible_water_in=self.maximum,
            water_alarm_state=self.alarm.state.value,
            sensor_fault_active=self.quality.fault_active,
            lifetime_run_suspect_samples=(
                self.quality.suspect_samples
            ),
            lifetime_run_fault_count=(
                self.quality.fault_count
            ),
            sensor_statuses=self.statuses,
            live_data=self.last_data,
        )

        self.counts.clear()
        self.minimum = None
        self.maximum = None
        self.last_summary = now


def main():
    parser = argparse.ArgumentParser(
        description="SumpPi continuous dry-run monitor"
    )

    parser.add_argument(
        "--live-dir",
        type=Path,
        default=DEFAULT_LIVE_DIR,
    )

    parser.add_argument(
        "--poll-interval",
        type=float,
        default=0.2,
    )

    parser.add_argument(
        "--summary-interval",
        type=float,
        default=300.0,
    )

    parser.add_argument(
        "--duration",
        type=float,
        default=0,
        help="Run duration in seconds; zero means unlimited",
    )

    args = parser.parse_args()

    for value in (
        args.poll_interval,
        args.summary_interval,
    ):
        if not math.isfinite(value) or value <= 0:
            parser.error("Intervals must be positive and finite")

    if (
        not math.isfinite(args.duration)
        or args.duration < 0
    ):
        parser.error("Invalid duration")

    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    monitor = DryRunMonitor(
        args.live_dir,
        args.summary_interval,
    )

    emit(
        "monitor_started",
        mode="dry_run",
        notifications_enabled=False,
        poll_interval=args.poll_interval,
        summary_interval=args.summary_interval,
        duration=args.duration,
    )

    try:
        while not stopping:
            if (
                args.duration
                and time.monotonic() - monitor.started
                >= args.duration
            ):
                break

            monitor.observe()
            time.sleep(args.poll_interval)

    finally:
        now = time.monotonic()

        monitor.summary(now)

        emit(
            "monitor_stopped",
            uptime_seconds=round(
                now - monitor.started, 3
            ),
        )


if __name__ == "__main__":
    main()
