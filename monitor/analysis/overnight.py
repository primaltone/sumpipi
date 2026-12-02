"""Read-only historical verification and incident analysis."""

import csv
import fcntl
import json
import os
import sqlite3
import time

from collections import Counter
from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path
from zoneinfo import ZoneInfo

from monitor.app.environment_quality import (
    load_policy,
    sql_classification,
)

from monitor.notifications.ntfy import notify


ROOT = Path.home() / "data"
SOURCE = ROOT / "sumppi.db"

REPORTS = (
    Path.home()
    / "logs/tasks/overnight-analysis"
)

ZONE = ZoneInfo("America/New_York")

THRESHOLDS = (1250, 1300, 1350, 1400)


def local(epoch):
    if epoch is None:
        return None

    return datetime.fromtimestamp(
        epoch, ZONE
    ).isoformat()


def readonly(path):
    db = sqlite3.connect(
        path.resolve().as_uri() + "?mode=ro",
        uri=True,
        timeout=5,
    )

    db.execute("PRAGMA query_only=ON")
    db.execute("PRAGMA cache_size=-32768")
    db.execute("PRAGMA temp_store=FILE")

    return db


def identity():
    info = SOURCE.stat()

    return {
        "path": str(SOURCE),
        "device": info.st_dev,
        "inode": info.st_ino,
        "size": info.st_size,
        "mtime_ns": info.st_mtime_ns,
    }


def write_json(name, data):
    path = REPORTS / name
    temporary = path.with_suffix(".tmp")

    temporary.write_text(
        json.dumps(data, indent=2)
        + "\n"
    )

    os.replace(temporary, path)


def write_csv(name, fields, rows):
    path = REPORTS / name
    temporary = path.with_suffix(".tmp")

    with temporary.open("w", newline="") as output:

        writer = csv.DictWriter(
            output,
            fieldnames=fields,
        )

        writer.writeheader()
        writer.writerows(rows)

    os.replace(temporary, path)


def send(message, title):
    try:
        notify(
            message,
            title=title,
            channel="development",
        )
    except Exception as exc:
        print(
            "Notification failed:",
            type(exc).__name__,
            flush=True,
        )


class Progress:

    def __init__(self, name):
        self.name = name
        self.started = time.monotonic()
        self.last = self.started
        self.last_notification = self.started

    def update(self, count, total=None):
        now = time.monotonic()

        if now - self.last < 60:
            return

        elapsed = now - self.started
        rate = count / max(elapsed, 1)

        message = (
            f"{self.name}: {count:,} observations; "
            f"{rate:,.0f}/s"
        )

        if total:
            message += (
                f"; {count/total*100:.2f}%"
                f"; ETA "
                f"{max(0,total-count)/max(rate,1)/60:.1f} min"
            )

        print(message, flush=True)

        self.last = now

        if now - self.last_notification >= 3600:
            send(
                message,
                "SumpPi historical analysis progress",
            )
            self.last_notification = now


def integrity():
    print(
        "Starting full SQLite integrity_check.",
        flush=True,
    )

    with closing(readonly(SOURCE)) as db:

        results = [
            row[0]
            for row in db.execute(
                "PRAGMA integrity_check"
            )
        ]

        foreign_keys = list(db.execute(
            "PRAGMA foreign_key_check"
        ))

    result = {
        "integrity_check": results,
        "foreign_key_violations": len(foreign_keys),
        "passed": (
            results == ["ok"]
            and not foreign_keys
        ),
    }

    write_json("db-008-integrity.json", result)

    if not result["passed"]:
        raise RuntimeError(
            "Historical database integrity failure."
        )

    return result


class Replay:

    def __init__(self, threshold):
        self.threshold = threshold
        self.pending = None
        self.recovery = None
        self.incident = None
        self.incidents = []
        self.previous = None

    def finish(self, reason):
        if self.incident is not None:

            event = self.incident

            event["end_epoch"] = self.previous
            event["end_local"] = local(self.previous)

            event["observed_span_seconds"] = (
                self.previous - event["start_epoch"]
            )

            event["end_reason"] = reason

            event["counter_unchanged"] = (
                event["counter_changes"] == 0
                and event["counter_unknown"] == 0
            )

            self.incidents.append(event)

        self.pending = None
        self.recovery = None
        self.incident = None

    def sample(self, epoch, height, cycles):

        if (
            self.previous is not None
            and epoch - self.previous > 15
        ):
            self.finish("measurement_gap")

        if height < 0 or height >= 3200:
            self.finish("questionable_measurement")
            self.previous = epoch
            return

        self.previous = epoch

        if self.incident is None:

            if height < self.threshold:
                self.pending = None
                return

            if self.pending is None:
                self.pending = (
                    epoch, height, cycles
                )
                return

            start, first_height, first_cycles = (
                self.pending
            )

            if epoch - start < 5:
                return

            self.incident = {
                "threshold_inches":
                    self.threshold / 100,
                "start_epoch": start,
                "start_local": local(start),
                "confirmed_epoch": epoch,
                "peak_inches":
                    max(height, first_height) / 100,
                "critical_observed":
                    max(height, first_height) >= 1800,
                "counter_changes": 0,
                "counter_unknown":
                    int(first_cycles is None),
                "last_counter": first_cycles,
            }

        event = self.incident

        event["peak_inches"] = max(
            event["peak_inches"],
            height / 100,
        )

        if height >= 1800:
            event["critical_observed"] = True

        if cycles is None:
            event["counter_unknown"] += 1

        elif event["last_counter"] is not None:

            if cycles != event["last_counter"]:
                event["counter_changes"] += 1

        event["last_counter"] = cycles

        if height <= self.threshold - 50:

            if self.recovery is None:
                self.recovery = epoch

            elif epoch - self.recovery >= 10:
                self.finish("confirmed_recovery")

        else:
            self.recovery = None


def replay():
    engines = [
        Replay(threshold)
        for threshold in THRESHOLDS
    ]

    progress = Progress("Water alarm replay")

    count = duplicates = 0
    previous = None

    with closing(readonly(SOURCE)) as db:

        cursor = db.execute("""
            SELECT timestamp_utc,
                   water_height_centi_in,
                   cycle_count
            FROM water_samples
            WHERE time_quality = 'resolved'
              AND timestamp_utc IS NOT NULL
            ORDER BY timestamp_utc, id
        """)

        for epoch, height, cycles in cursor:

            count += 1

            if epoch == previous:
                duplicates += 1
                continue

            previous = epoch

            for engine in engines:
                engine.sample(
                    epoch, height, cycles
                )

            if count % 10000 == 0:
                progress.update(count, 54775708)

    results = []

    for engine in engines:

        engine.finish("end_of_history")

        events = engine.incidents

        for event in events:
            event.pop("last_counter", None)

        seasons = Counter()

        for event in events:

            month = datetime.fromtimestamp(
                event["start_epoch"], ZONE
            ).month

            season = (
                "winter" if month in (12, 1, 2)
                else "spring" if month in (3, 4, 5)
                else "summer" if month in (6, 7, 8)
                else "fall"
            )

            seasons[season] += 1

        summary = {
            "threshold_inches":
                engine.threshold / 100,
            "incidents": len(events),
            "confirmed_recoveries": sum(
                e["end_reason"] == "confirmed_recovery"
                for e in events
            ),
            "critical_observed": sum(
                e["critical_observed"]
                for e in events
            ),
            "observed_span_hours": sum(
                e["observed_span_seconds"]
                for e in events
            ) / 3600,
            "unchanged_counter_5min_candidates": sum(
                e["counter_unchanged"]
                and e["observed_span_seconds"] >= 300
                for e in events
            ),
            "seasonal_incidents": dict(seasons),
        }

        results.append(summary)

        fields = [
            "threshold_inches",
            "start_epoch",
            "start_local",
            "confirmed_epoch",
            "end_epoch",
            "end_local",
            "observed_span_seconds",
            "peak_inches",
            "critical_observed",
            "counter_changes",
            "counter_unknown",
            "counter_unchanged",
            "end_reason",
        ]

        write_csv(
            f"alm-004-{engine.threshold}.csv",
            fields,
            events,
        )

    result = {
        "observations_scanned": count,
        "duplicate_timestamps_skipped": duplicates,
        "maximum_gap_seconds": 15,
        "activation_seconds": 5,
        "recovery_seconds": 10,
        "hysteresis_inches": 0.5,
        "critical_observed_inches": 18,
        "results": results,
    }

    write_json("alm-004-replay.json", result)

    return result


def pump_analysis():

    path = ROOT / "sumppi-pump.db"

    with closing(readonly(path)) as db:

        metadata = dict(db.execute(
            "SELECT key, value FROM metadata"
        ))

        info = identity()

        for key in (
            "device", "inode", "size", "mtime_ns"
        ):

            if metadata.get(
                "source_" + key
            ) != str(info[key]):
                raise RuntimeError(
                    "Pump projection identity mismatch."
                )

        rows = db.execute("""
            SELECT id, completion_epoch,
                   cycle_count, runtime_ms,
                   flags_json
            FROM activity
            WHERE run_id = ?
              AND status = 'accepted'
              AND cycle_count > 0
              AND runtime_ms >= cycle_count * 30000
            ORDER BY completion_epoch, id
        """, (int(metadata["run_id"]),))

        events = []

        for aid, epoch, cycles, runtime, flags in rows:

            average = runtime / cycles / 1000

            events.append({
                "activity_id": aid,
                "completion_epoch": epoch,
                "completion_local": local(epoch),
                "cycle_count": cycles,
                "runtime_seconds": runtime / 1000,
                "average_cycle_seconds": average,
                "candidate_type": (
                    "long_completed_cycle"
                    if cycles == 1
                    else "long_average_cycle_interval"
                ),
                "flags_json": flags,
            })

        daily = db.execute("""
            SELECT date(completion_epoch, 'unixepoch'),
                   SUM(cycle_count),
                   SUM(runtime_ms)
            FROM activity
            WHERE run_id = ?
              AND status = 'accepted'
              AND time_quality = 'resolved'
            GROUP BY 1
            ORDER BY 2 DESC
            LIMIT 100
        """, (int(metadata["run_id"]),)).fetchall()

    fields = [
        "activity_id",
        "completion_epoch",
        "completion_local",
        "cycle_count",
        "runtime_seconds",
        "average_cycle_seconds",
        "candidate_type",
        "flags_json",
    ]

    write_csv(
        "pm-001-long-cycles.csv",
        fields,
        events,
    )

    write_csv(
        "pm-001-busiest-utc-days.csv",
        [
            "utc_date",
            "cycles",
            "runtime_seconds",
        ],
        [
            {
                "utc_date": date,
                "cycles": cycles,
                "runtime_seconds": runtime / 1000,
            }
            for date, cycles, runtime in daily
        ],
    )

    result = {
        "long_cycle_candidates": len(events),
        "single_cycle_candidates": sum(
            e["cycle_count"] == 1
            for e in events
        ),
        "average_runtime_threshold_seconds": 30,
        "candidates_over_60_seconds": sum(
            e["average_cycle_seconds"] >= 60
            for e in events
        ),
        "candidates_over_300_seconds": sum(
            e["average_cycle_seconds"] >= 300
            for e in events
        ),
        "longest_candidates": sorted(
            events,
            key=lambda e: e["average_cycle_seconds"],
            reverse=True,
        )[:20],
    }

    write_json("pm-001-pump-analysis.json", result)

    return result


def environment_episodes():

    policy = load_policy()
    expression, parameters = sql_classification(policy)

    progress = Progress("Environmental fault analysis")

    counts = Counter()
    episodes = []

    event = None
    previous_valid = None
    scanned = 0

    def finish(reason, subsequent=None):

        nonlocal event

        if event is None:
            return

        event["duration_seconds"] = (
            event["end_epoch"] - event["start_epoch"]
        )

        event["start_local"] = local(
            event["start_epoch"]
        )

        event["end_local"] = local(
            event["end_epoch"]
        )

        event["end_reason"] = reason

        event["subsequent_valid"] = (
            json.dumps(subsequent)
            if subsequent is not None else None
        )

        episodes.append(event)

        event = None

    with closing(readonly(SOURCE)) as db:

        cursor = db.execute("""
            SELECT timestamp_utc,
                   temperature_centi_f,
                   humidity_centi_pct,
        """ + expression + """ AS quality
            FROM environment_samples
            WHERE time_quality = 'resolved'
              AND timestamp_utc IS NOT NULL
            ORDER BY timestamp_utc, id
        """, parameters)

        for epoch, temperature, humidity, quality in cursor:

            scanned += 1
            counts[quality] += 1

            measurement = {
                "timestamp": local(epoch),
                "temperature_f": temperature / 100,
                "humidity_pct": humidity / 100,
            }

            if event is not None:

                if epoch - event["end_epoch"] > 180:
                    finish("measurement_gap")

            if quality == "valid":

                finish(
                    "valid_measurement",
                    measurement,
                )

                previous_valid = measurement

            else:

                if event is None:

                    event = {
                        "start_epoch": epoch,
                        "end_epoch": epoch,
                        "suspect": 0,
                        "invalid": 0,
                        "minimum_temperature_f":
                            temperature / 100,
                        "maximum_temperature_f":
                            temperature / 100,
                        "minimum_humidity_pct":
                            humidity / 100,
                        "maximum_humidity_pct":
                            humidity / 100,
                        "preceding_valid":
                            json.dumps(previous_valid),
                    }

                event["end_epoch"] = epoch
                event[quality] += 1

                for field, value, operation in (
                    (
                        "minimum_temperature_f",
                        temperature / 100, min
                    ),
                    (
                        "maximum_temperature_f",
                        temperature / 100, max
                    ),
                    (
                        "minimum_humidity_pct",
                        humidity / 100, min
                    ),
                    (
                        "maximum_humidity_pct",
                        humidity / 100, max
                    ),
                ):
                    event[field] = operation(
                        event[field], value
                    )

            if scanned % 10000 == 0:
                progress.update(scanned, 41736102)

    finish("end_of_history")

    fields = [
        "start_epoch",
        "end_epoch",
        "start_local",
        "end_local",
        "duration_seconds",
        "suspect",
        "invalid",
        "minimum_temperature_f",
        "maximum_temperature_f",
        "minimum_humidity_pct",
        "maximum_humidity_pct",
        "preceding_valid",
        "subsequent_valid",
        "end_reason",
    ]

    write_csv(
        "dq-003-environment-episodes.csv",
        fields,
        episodes,
    )

    annual = Counter(
        e["start_local"][:4]
        for e in episodes
    )

    result = {
        "policy_version": policy.version,
        "observations_scanned": scanned,
        "quality_counts": dict(counts),
        "maximum_episode_gap_seconds": 180,
        "episodes": len(episodes),
        "annual_episodes": dict(sorted(annual.items())),
        "longest_episodes": sorted(
            episodes,
            key=lambda e: e["duration_seconds"],
            reverse=True,
        )[:20],
    }

    write_json(
        "dq-003-environment-analysis.json",
        result,
    )

    return result


def verify_prerequisites():

    for filename, table in (
        ("sumppi-summary.db", "summary_metadata"),
        ("sumppi-environment-summary.db", "metadata"),
    ):

        with closing(readonly(ROOT / filename)) as db:

            row = db.execute(
                f"SELECT value FROM {table} "
                "WHERE key = 'historical_build_complete'"
            ).fetchone()

            if row != ("true",):
                raise RuntimeError(
                    f"Incomplete prerequisite: {filename}"
                )


def main():

    REPORTS.mkdir(
        parents=True,
        exist_ok=True,
    )

    lock_path = str(SOURCE) + ".import.lock"

    with os.fdopen(os.open(
        lock_path,
        os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
        0o600,
    ), "a+") as lock:

        fcntl.flock(
            lock,
            fcntl.LOCK_EX | fcntl.LOCK_NB,
        )

        verify_prerequisites()

        initial = identity()

        wal = Path(str(SOURCE) + "-wal")

        if wal.exists() and wal.stat().st_size:
            raise RuntimeError(
                "Historical source WAL is nonempty."
            )

        checkpoint = REPORTS / "night-001-status.json"

        if checkpoint.exists():

            state = json.loads(
                checkpoint.read_text()
            )

            if state["source_identity"] != initial:
                raise RuntimeError(
                    "Historical source changed."
                )

            if state["analysis_version"] != "1.0.0":
                raise RuntimeError(
                    "Analysis version changed."
                )

        else:
            state = {
                "analysis_version": "1.0.0",
                "source_identity": initial,
                "stages": {},
            }

        stages = (
            ("DB-008", integrity),
            ("ALM-004", replay),
            ("PM-001", pump_analysis),
            ("DQ-003", environment_episodes),
        )

        for name, function in stages:

            if state["stages"].get(
                name, {}
            ).get("status") == "complete":

                print(
                    f"{name}: Already complete.",
                    flush=True,
                )

                continue

            started = time.monotonic()

            state["stages"][name] = {
                "status": "running",
                "started_at": datetime.now(
                    timezone.utc
                ).isoformat(),
            }

            write_json(
                checkpoint.name, state
            )

            send(
                f"Starting {name}",
                "SumpPi overnight analysis",
            )

            print(
                f"=== Starting {name} ===",
                flush=True,
            )

            try:

                result = function()

                if identity() != initial:
                    raise RuntimeError(
                        "Historical source changed."
                    )

                state["stages"][name].update({
                    "status": "complete",
                    "elapsed_seconds":
                        time.monotonic() - started,
                    "result": result,
                })

            except Exception as exc:

                state["stages"][name].update({
                    "status": "failed",
                    "error": str(exc),
                })

                write_json(
                    checkpoint.name, state
                )

                raise

            write_json(
                checkpoint.name, state
            )

            elapsed = time.monotonic() - started

            send(
                f"{name} complete in {elapsed/60:.1f} min",
                "SumpPi overnight analysis",
            )

            print(
                f"=== {name} COMPLETE "
                f"({elapsed:.2f}s) ===",
                flush=True,
            )

        print(
            "ALL OVERNIGHT ANALYSIS STAGES COMPLETE.",
            flush=True,
        )


if __name__ == "__main__":
    main()
