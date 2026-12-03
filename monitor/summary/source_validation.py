"""Validate summaries against a frozen historical source."""

import json

from pathlib import Path


def source_identity(database):
    path = Path(database).resolve()
    info = path.stat()

    return {
        "path": str(path),
        "device": info.st_dev,
        "inode": info.st_ino,
        "size": info.st_size,
        "mtime_ns": info.st_mtime_ns,
    }


def source_matches(database, metadata):
    try:
        path = Path(database).resolve()
        wal = Path(str(path) + "-wal")

        if wal.exists() and wal.stat().st_size:
            return False

        return (
            metadata.get("historical_build_complete") == "true"
            and json.loads(metadata["source_identity"])
            == source_identity(path)
        )

    except (OSError, ValueError, KeyError, TypeError):
        return False
