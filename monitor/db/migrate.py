"""Offline, backed-up SQLite schema migrations."""

import argparse
import os
import sqlite3
from contextlib import closing

from datetime import datetime, timezone
from pathlib import Path


LATEST_VERSION = 2

MIGRATIONS = {
    2: Path(__file__).with_name("migrations")
       / "002_activity.sql"
}


def database_version(db):
    rows = db.execute(
        "SELECT version FROM schema_version ORDER BY version"
    ).fetchall()

    versions = [row[0] for row in rows]

    if not versions:
        raise RuntimeError("Missing schema version")

    if versions != list(range(1, versions[-1] + 1)):
        raise RuntimeError("Invalid schema version history")

    return versions[-1]


def validate_database(db):
    integrity = db.execute(
        "PRAGMA integrity_check"
    ).fetchall()

    if integrity != [("ok",)]:
        raise RuntimeError(
            f"Database integrity failure: {integrity}"
        )

    violations = db.execute(
        "PRAGMA foreign_key_check"
    ).fetchall()

    if violations:
        raise RuntimeError(
            f"Foreign key violations: {violations}"
        )


def create_backup(db, path):
    path = Path(path)

    fd = os.open(
        path,
        os.O_CREAT | os.O_EXCL | os.O_WRONLY,
        0o640
    )

    os.close(fd)

    try:
        with closing(sqlite3.connect(path)) as backup, backup:
            db.backup(backup)

            backup.execute("PRAGMA foreign_keys=ON")

            validate_database(backup)

            if database_version(backup) != database_version(db):
                raise RuntimeError("Backup version mismatch")

    except BaseException:
        path.unlink(missing_ok=True)
        raise

    return path


def migration_body(path):
    """Remove the SQL file's outer transaction wrapper."""

    text = Path(path).read_text().strip()

    if not text.startswith("BEGIN;"):
        raise RuntimeError("Missing migration BEGIN")

    if not text.endswith("COMMIT;"):
        raise RuntimeError("Missing migration COMMIT")

    return text[len("BEGIN;"):-len("COMMIT;")]


def apply_migration(db, target, path):
    current = database_version(db)

    if target != current + 1:
        raise RuntimeError("Nonsequential migration")

    if db.in_transaction:
        raise RuntimeError("Unexpected active transaction")

    body = migration_body(path)

    try:
        db.executescript(
            "BEGIN IMMEDIATE;\n" + body
        )

        if not db.in_transaction:
            raise RuntimeError(
                "Migration ended transaction prematurely"
            )

        if database_version(db) != target:
            raise RuntimeError("Migration version mismatch")

        validate_database(db)

        db.commit()

    except BaseException:
        if db.in_transaction:
            db.rollback()

        raise


def migrate_database(path, *, target=LATEST_VERSION):
    """Migrate an existing database during exclusive maintenance.

    Other database writers must be stopped before invoking
    this utility. Readers should also be disconnected.
    """

    path = Path(path).expanduser().resolve()

    if not path.is_file():
        raise FileNotFoundError(path)

    db = sqlite3.connect(
        path.as_uri() + "?mode=rw",
        uri=True,
        timeout=5
    )

    try:
        db.execute("PRAGMA foreign_keys=ON")
        db.execute("PRAGMA busy_timeout=5000")

        current = database_version(db)

        if not current <= target <= LATEST_VERSION:
            raise RuntimeError(
                f"Unsupported migration: {current} -> {target}"
            )

        validate_database(db)

        if current == target:
            return None

        for version in range(current + 1, target + 1):
            if version not in MIGRATIONS:
                raise RuntimeError(
                    f"Missing migration {version}"
                )

        stamp = datetime.now(timezone.utc).strftime(
            "%Y%m%dT%H%M%S%fZ"
        )

        backup_path = path.with_name(
            f"{path.name}.pre-v{target}-{stamp}.bak"
        )

        create_backup(db, backup_path)

        for version in range(current + 1, target + 1):
            apply_migration(
                db,
                version,
                MIGRATIONS[version]
            )

        validate_database(db)

        return backup_path

    finally:
        db.close()


def main():
    parser = argparse.ArgumentParser(
        description=__doc__
    )

    parser.add_argument(
        "--database",
        type=Path,
        required=True
    )

    args = parser.parse_args()

    backup = migrate_database(args.database)

    if backup is None:
        print("Database already at current schema version.")

    else:
        print(f"Pre-migration backup: {backup}")
        print(f"Schema version: {LATEST_VERSION}")


if __name__ == "__main__":
    main()
