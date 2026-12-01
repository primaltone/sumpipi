"""SumpPi database initialization and connection helpers."""

import argparse
import os
import sqlite3
from pathlib import Path

from monitor.db.migrate import (
    LATEST_VERSION,
    MIGRATIONS,
    apply_migration,
    database_version
)


SCHEMA_VERSION = LATEST_VERSION

SCHEMA_PATH = Path(__file__).with_name("schema.sql")

DEFAULT_DATABASE = (
    Path.home() / "data" / "sumppi.db"
)

DEVELOPMENT_DATABASE = (
    Path.home() / "data" / "sumppi-dev.db"
)


def connect_database(path, *, readonly=True):
    """Open an existing database without implicitly creating one."""

    path = Path(path).expanduser().resolve()

    mode = "ro" if readonly else "rw"

    connection = sqlite3.connect(
        path.as_uri() + "?mode=" + mode,
        uri=True,
        timeout=5.0
    )

    try:
        connection.row_factory = sqlite3.Row

        connection.execute("PRAGMA foreign_keys=ON")
        connection.execute("PRAGMA busy_timeout=5000")

        if readonly:
            connection.execute("PRAGMA query_only=ON")

        version = database_version(connection)

        if version != SCHEMA_VERSION:
            raise RuntimeError(
                f"Unsupported schema version: {version}; "
                f"expected {SCHEMA_VERSION}"
            )

        return connection

    except BaseException:
        connection.close()
        raise


def initialize_database(path):
    """Create a new database, refusing to overwrite existing files."""

    path = Path(path).expanduser().resolve()

    path.parent.mkdir(
        parents=True,
        exist_ok=True,
        mode=0o750
    )

    schema = SCHEMA_PATH.read_text(encoding="utf-8")

    # Exclusive creation prevents accidental overwrite.
    fd = os.open(
        path,
        os.O_CREAT | os.O_EXCL | os.O_WRONLY,
        0o640
    )

    os.close(fd)

    connection = None

    try:
        connection = sqlite3.connect(
            path,
            timeout=5.0
        )

        mode = connection.execute(
            "PRAGMA journal_mode=WAL"
        ).fetchone()[0]

        if mode.lower() != "wal":
            raise RuntimeError(
                f"Unable to enable WAL: {mode}"
            )

        connection.execute("PRAGMA foreign_keys=ON")

        connection.executescript(schema)

        # Build the latest schema using the same
        # migrations used for existing databases.
        for target in range(
            database_version(connection) + 1,
            SCHEMA_VERSION + 1
        ):
            apply_migration(
                connection,
                target,
                MIGRATIONS[target]
            )


        version = database_version(connection)

        if version != SCHEMA_VERSION:
            raise RuntimeError(
                f"Unexpected schema version: {version}"
            )

        integrity = connection.execute(
            "PRAGMA integrity_check"
        ).fetchone()[0]

        if integrity != "ok":
            raise RuntimeError(
                f"Integrity check failed: {integrity}"
            )

        violations = connection.execute(
            "PRAGMA foreign_key_check"
        ).fetchall()

        if violations:
            raise RuntimeError(
                f"Foreign key violations: {violations}"
            )

        connection.close()
        connection = None

    except BaseException:
        if connection is not None:
            connection.close()

        for suffix in ("-wal", "-shm", ""):
            Path(str(path) + suffix).unlink(
                missing_ok=True
            )

        raise

    return path


def main():
    parser = argparse.ArgumentParser(
        description="Initialize a new SumpPi database"
    )

    parser.add_argument(
        "--database",
        required=True,
        type=Path,
        help="Path to a new database file"
    )

    args = parser.parse_args()

    path = initialize_database(args.database)

    print("Database initialized:", path)
    print("Schema version:", SCHEMA_VERSION)


if __name__ == "__main__":
    main()
