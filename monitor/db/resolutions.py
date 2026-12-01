"""Evidence-backed historical counter resolutions."""

import hashlib
import json
from pathlib import Path

from monitor.db.parser import parse_record
from monitor.db.counters import CounterSample


DEFAULT_CONFIG = (
    Path(__file__).resolve().parents[1]
    / "config/counter_resolutions.json"
)


class ResolutionError(RuntimeError):
    """A documented resolution cannot be safely applied."""


def load_resolutions(path=DEFAULT_CONFIG):

    config = json.loads(Path(path).read_text())

    if config["schema_version"] != 1:
        raise ResolutionError(
            "Unsupported resolution configuration"
        )

    resolutions = {}
    identifiers = set()

    for entry in config["resolutions"]:

        if entry["action"] != "confirm_permanent_reset":
            raise ResolutionError(
                "Unsupported resolution action"
            )

        key = (
            entry["source_path"],
            entry["source_offset"]
        )

        if key in resolutions or entry["id"] in identifiers:
            raise ResolutionError(
                "Duplicate resolution"
            )

        if not entry["reason"].strip():
            raise ResolutionError(
                "Missing resolution reason"
            )

        relative = Path(entry["source_path"])

        if (
            relative.is_absolute()
            or ".." in relative.parts
            or entry["source_offset"] < 0
            or entry["source_line"] < 2
        ):
            raise ResolutionError(
                "Invalid resolution source location"
            )

        resolutions[key] = entry
        identifiers.add(entry["id"])

    return resolutions


def verify_resolution(
    entry,
    previous,
    current,
    *,
    log_root
):

    def require(condition, message):

        if not condition:
            raise ResolutionError(
                f"{entry['id']}: {message}"
            )

    require(
        previous is not None,
        "Missing preceding observation"
    )

    require(
        current["relative_path"] == entry["source_path"],
        "Source path mismatch"
    )

    require(
        current["source_offset"] == entry["source_offset"],
        "Source offset mismatch"
    )

    require(
        current["source_line"] == entry["source_line"],
        "Source line mismatch"
    )

    require(
        current["timestamp_raw"] == entry["timestamp_raw"],
        "Timestamp mismatch"
    )

    require(
        previous["source_file_id"]
        == current["source_file_id"]
        and previous["source_line"] + 1
        == current["source_line"],
        "Preceding observation is not adjacent"
    )

    old = CounterSample.from_record(previous)
    new = CounterSample.from_record(current)

    expected_old = (
        entry["previous_cycles"],
        entry["previous_runtime_ms"]
    )

    expected_new = (
        entry["current_cycles"],
        entry["current_runtime_ms"]
    )

    require(
        (old.cycles, old.runtime_ms) == expected_old,
        "Previous database counters mismatch"
    )

    require(
        (new.cycles, new.runtime_ms) == expected_new,
        "Current database counters mismatch"
    )

    path = Path(log_root) / entry["source_path"]

    with path.open("rb") as stream:

        stream.seek(previous["source_offset"])
        previous_raw = stream.readline(4097)

        require(
            stream.tell() == current["source_offset"],
            "Original records are not adjacent"
        )

        current_raw = stream.readline(4097)

    digest = hashlib.sha256(current_raw).hexdigest()

    require(
        digest == entry["record_sha256"],
        "Original record fingerprint mismatch"
    )

    old_raw = CounterSample.from_record(
        parse_record(previous_raw, "water")
    )

    new_raw = CounterSample.from_record(
        parse_record(current_raw, "water")
    )

    require(
        (old_raw.cycles, old_raw.runtime_ms)
        == expected_old,
        "Previous original counters mismatch"
    )

    require(
        (new_raw.cycles, new_raw.runtime_ms)
        == expected_new,
        "Current original counters mismatch"
    )

    require(
        new_raw.timestamp_raw == entry["timestamp_raw"],
        "Original timestamp mismatch"
    )


def persist_resolution(db, entry, current):

    evidence = json.dumps(
        entry,
        sort_keys=True,
        separators=(",", ":")
    )

    values = (
        current["source_file_id"],
        entry["source_offset"],
        str(entry["previous_cycles"]),
        str(entry["previous_runtime_ms"]),
        str(entry["current_cycles"]),
        str(entry["current_runtime_ms"]),
        entry["action"],
        entry["reason"],
        evidence
    )

    existing = db.execute("""
        SELECT id,
               expected_previous_cycles,
               expected_previous_runtime_ms,
               expected_current_cycles,
               expected_current_runtime_ms,
               decision,
               reason,
               evidence
        FROM counter_resolutions
        WHERE source_file_id = ?
          AND source_offset = ?
    """, values[:2]).fetchall()

    if existing:

        if (
            len(existing) != 1
            or tuple(existing[0])[1:] != values[2:]
        ):
            raise ResolutionError(
                "Conflicting stored resolution"
            )

        return existing[0]["id"]

    cursor = db.execute("""
        INSERT INTO counter_resolutions (
            source_file_id,
            source_offset,
            expected_previous_cycles,
            expected_previous_runtime_ms,
            expected_current_cycles,
            expected_current_runtime_ms,
            decision,
            reason,
            evidence
        )
        VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
    """, values)

    return cursor.lastrowid
