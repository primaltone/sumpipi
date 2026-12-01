"""Discover historical SumpPi sensor log files."""

from dataclasses import dataclass
from datetime import date, datetime
from pathlib import Path
import stat
from zoneinfo import ZoneInfo


SENSOR_FILES = {
    "sump_distance.txt": "water",
    "temp_humidity.txt": "environment",
}

DEFAULT_LOG_ROOT = Path.home() / "logs"

LOCAL_ZONE = ZoneInfo("America/New_York")


@dataclass(frozen=True, slots=True)
class SourceFile:
    path: Path
    relative_path: str
    sensor_type: str
    log_date: str
    size_bytes: int
    mtime_ns: int
    device: int
    inode: int


def discover_files(
    root=DEFAULT_LOG_ROOT,
    *,
    first_date=None,
    last_date=None,
    sensor_type=None,
    include_today=False,
    today=None,
):
    """Return closed historical files in source order.

    Current-day and future-dated files are excluded
    by default. Symbolic links are not followed.
    """

    root = Path(root).resolve(strict=True)

    if not root.is_dir():
        raise NotADirectoryError(root)

    if today is None:
        today = datetime.now(LOCAL_ZONE).date()

    first = (
        date.fromisoformat(first_date)
        if first_date is not None else date.min
    )

    last = (
        date.fromisoformat(last_date)
        if last_date is not None else date.max
    )

    if first > last:
        raise ValueError("Invalid date range")

    if sensor_type not in (
        None, "water", "environment"
    ):
        raise ValueError("Invalid sensor type")

    sources = []

    for directory in sorted(root.iterdir()):

        if directory.is_symlink():
            continue

        if not directory.is_dir():
            continue

        try:
            day = date.fromisoformat(directory.name)
        except ValueError:
            continue

        if day.isoformat() != directory.name:
            continue

        if not first <= day <= last:
            continue

        if day > today:
            continue

        if day == today and not include_today:
            continue

        for filename, kind in SENSOR_FILES.items():

            if sensor_type is not None:
                if kind != sensor_type:
                    continue

            path = directory / filename

            try:
                metadata = path.lstat()
            except FileNotFoundError:
                continue

            if not stat.S_ISREG(metadata.st_mode):
                continue

            sources.append(
                SourceFile(
                    path=path,
                    relative_path=(
                        path.relative_to(root).as_posix()
                    ),
                    sensor_type=kind,
                    log_date=day.isoformat(),
                    size_bytes=metadata.st_size,
                    mtime_ns=metadata.st_mtime_ns,
                    device=metadata.st_dev,
                    inode=metadata.st_ino,
                )
            )

    return sources
