"""Hourly progress for active historical summary builds."""

import sqlite3
import subprocess

from contextlib import closing
from pathlib import Path

from monitor.notifications.ntfy import notify


ROOT = Path.home() / "data"

TASKS = (
    (
        "sumppi-water-summary",
        "Water",
        "sumppi-summary.db",
        "water_build_checkpoint",
        "observation_count",
    ),
    (
        "sumppi-environment-summary",
        "Environment",
        "sumppi-environment-summary.db",
        "checkpoints",
        "observed",
    ),
)


def main():

    for service, label, filename, table, column in TASKS:

        active = subprocess.run(
            [
                "systemctl", "is-active",
                "--quiet", service,
            ],
            check=False,
        ).returncode == 0

        if not active:
            continue

        path = ROOT / filename

        with closing(sqlite3.connect(
            path.as_uri() + "?mode=ro",
            uri=True,
            timeout=5,
        )) as db:

            days, samples = db.execute(
                f"SELECT COUNT(*), "
                f"COALESCE(SUM({column}), 0) "
                f"FROM {table}"
            ).fetchone()

        message = (
            f"{label}: {days:,}/3,271 days "
            f"({days/3271*100:.2f}%)\n"
            f"{samples:,} resolved observations"
        )

        print(message, flush=True)

        notify(
            message,
            title=f"SumpPi {label} summary progress",
            channel="development",
        )


if __name__ == "__main__":
    main()
