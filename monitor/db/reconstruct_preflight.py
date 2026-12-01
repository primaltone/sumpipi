"""Verify readiness for full historical reconstruction."""

import shutil
import subprocess

from contextlib import closing
from pathlib import Path

from monitor.db.initialize import connect_database
from monitor.db.resolutions import load_resolutions


DATABASE = Path.home() / "data/sumppi.db"
IMPORT_SERVICE = "sumppi-import.service"

EXPECTED_FILES = 5691
EXPECTED_WATER_FILES = 3204
EXPECTED_ENVIRONMENT_FILES = 2487
EXPECTED_BYTES = 7044846969
CUTOFF = "2026-11-30"

MIN_FREE_BYTES = 10 * 1024**3


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def main():

    output = subprocess.check_output([
        "systemctl", "show", IMPORT_SERVICE,
        "-p", "ActiveState",
        "-p", "SubState",
        "-p", "Result",
        "-p", "ExecMainStatus",
    ], text=True)

    print(output, end="")

    properties = dict(
        line.split("=", 1)
        for line in output.splitlines()
        if "=" in line
    )

    require(
        properties.get("ActiveState") == "inactive",
        "Historical import is not inactive"
    )

    require(
        properties.get("Result") == "success"
        and properties.get("ExecMainStatus") == "0",
        "Historical import did not finish successfully"
    )

    with closing(connect_database(DATABASE)) as db:

        rows = db.execute("""
            SELECT
                sensor_type,
                import_status,
                COUNT(*) AS files,
                SUM(size_bytes) AS bytes,
                SUM(imported_bytes) AS imported_bytes,
                SUM(valid_records) AS observations,
                SUM(invalid_records) AS rejected
            FROM source_files
            GROUP BY sensor_type, import_status
        """).fetchall()

        for row in rows:
            print(dict(row))

        require(
            all(row["import_status"] == "complete"
                for row in rows),
            "Incomplete historical source files"
        )

        require(
            sum(row["files"] for row in rows)
            == EXPECTED_FILES,
            "Unexpected historical source count"
        )

        counts = {
            row["sensor_type"]: row["files"]
            for row in rows
        }

        require(
            counts.get("water") == EXPECTED_WATER_FILES,
            "Unexpected water source count"
        )

        require(
            counts.get("environment")
            == EXPECTED_ENVIRONMENT_FILES,
            "Unexpected environment source count"
        )

        require(
            sum(row["bytes"] for row in rows)
            == EXPECTED_BYTES,
            "Unexpected historical source byte count"
        )

        require(
            sum(row["imported_bytes"] for row in rows)
            == EXPECTED_BYTES,
            "Historical byte coverage incomplete"
        )

        latest = db.execute("""
            SELECT MAX(log_date) FROM source_files
        """).fetchone()[0]

        require(
            latest == CUTOFF,
            "Unexpected historical cutoff"
        )

        existing_runs = db.execute("""
            SELECT COUNT(*) FROM reconstruction_runs
        """).fetchone()[0]

        require(
            existing_runs == 0,
            "Existing reconstruction runs require review"
        )

    free = shutil.disk_usage(DATABASE.parent).free

    print(f"Available storage: {free / 1024**3:.2f} GiB")

    require(
        free >= MIN_FREE_BYTES,
        "Insufficient free storage"
    )

    resolutions = load_resolutions()

    print("Configured resolutions:", len(resolutions))
    print("Historical cutoff:", CUTOFF)
    print("Reconstruction preflight: PASS")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
