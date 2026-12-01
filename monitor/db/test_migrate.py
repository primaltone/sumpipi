import sqlite3
from contextlib import closing
import tempfile
import unittest

from pathlib import Path
from unittest.mock import patch

from monitor.db.migrate import (
    apply_migration,
    database_version,
    migrate_database,
    validate_database
)


DB_DIR = Path(__file__).resolve().parent


class MigrationTests(unittest.TestCase):

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.path = Path(self.temp.name) / "test.db"

        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("PRAGMA journal_mode=WAL")
            db.execute("PRAGMA foreign_keys=ON")

            db.executescript(
                (DB_DIR / "schema.sql").read_text()
            )

            db.execute("""
                INSERT INTO source_files (
                    id, relative_path, sensor_type,
                    log_date, size_bytes, mtime_ns
                ) VALUES (
                    1, '2019-02-04/sump_distance.txt',
                    'water', '2019-02-04', 1000, 1
                )
            """)

            db.execute("""
                INSERT INTO water_samples (
                    id, source_file_id, source_offset,
                    source_line, timestamp_raw,
                    timestamp_local, time_quality,
                    water_height_centi_in,
                    runtime_ms, cycle_count
                ) VALUES (
                    1, 1, 0, 1,
                    '2019-02-04 12:00:00',
                    '2019-02-04 12:00:00',
                    'unresolved', 1048,
                    225610670, 32374
                )
            """)

    def version(self, path=None):
        with closing(sqlite3.connect(path or self.path)) as db, db:
            return database_version(db)

    def sample(self, path=None):
        with closing(sqlite3.connect(path or self.path)) as db, db:
            return db.execute("""
                SELECT cycle_count, runtime_ms
                FROM water_samples
            """).fetchone()

    def bad_migration(self, body):
        path = Path(self.temp.name) / "bad.sql"

        path.write_text(
            "BEGIN;\n" + body + "\nCOMMIT;\n"
        )

        return path

    def test_upgrade(self):
        migrate_database(self.path)
        self.assertEqual(self.version(), 2)

    def test_preserves_existing_data(self):
        before = self.sample()
        migrate_database(self.path)
        self.assertEqual(self.sample(), before)

    def test_backup_preserves_version(self):
        backup = migrate_database(self.path)
        self.assertEqual(self.version(backup), 1)

    def test_backup_preserves_data(self):
        before = self.sample()
        backup = migrate_database(self.path)
        self.assertEqual(self.sample(backup), before)

    def test_backup_includes_committed_wal_data(self):
        writer = sqlite3.connect(self.path)

        try:
            writer.execute("""
                UPDATE water_samples
                SET cycle_count = 32375
            """)

            writer.commit()

            backup = migrate_database(self.path)

            self.assertEqual(
                self.sample(backup),
                (32375, 225610670)
            )

        finally:
            writer.close()

    def test_repeat_is_noop(self):
        migrate_database(self.path)

        self.assertIsNone(
            migrate_database(self.path)
        )

        backups = list(
            self.path.parent.glob("*.bak")
        )

        self.assertEqual(len(backups), 1)

    def test_missing_database(self):
        missing = self.path.parent / "missing.db"

        with self.assertRaises(FileNotFoundError):
            migrate_database(missing)

        self.assertFalse(missing.exists())

    def test_unsupported_target(self):
        with self.assertRaises(RuntimeError):
            migrate_database(self.path, target=999)

        self.assertEqual(self.version(), 1)

    def test_downgrade_rejected(self):
        migrate_database(self.path)

        with self.assertRaises(RuntimeError):
            migrate_database(self.path, target=1)

        self.assertEqual(self.version(), 2)

    def test_sql_failure_rolls_back(self):
        migration = self.bad_migration("""
            CREATE TABLE temporary_table (id INTEGER);
            INSERT INTO nonexistent_table VALUES (1);
        """)

        with closing(sqlite3.connect(self.path)) as db, db:
            with self.assertRaises(sqlite3.Error):
                apply_migration(db, 2, migration)

            count = db.execute("""
                SELECT COUNT(*)
                FROM sqlite_master
                WHERE name = 'temporary_table'
            """).fetchone()[0]

            self.assertEqual(count, 0)
            self.assertEqual(database_version(db), 1)

    def test_missing_version_update_rolls_back(self):
        migration = self.bad_migration("""
            CREATE TABLE temporary_table (id INTEGER);
        """)

        with closing(sqlite3.connect(self.path)) as db, db:
            with self.assertRaises(RuntimeError):
                apply_migration(db, 2, migration)

            self.assertEqual(database_version(db), 1)

            count = db.execute("""
                SELECT COUNT(*)
                FROM sqlite_master
                WHERE name = 'temporary_table'
            """).fetchone()[0]

            self.assertEqual(count, 0)

    def test_failed_migration_retains_backup(self):
        migration = self.bad_migration("""
            INSERT INTO nonexistent_table VALUES (1);
        """)

        with patch(
            "monitor.db.migrate.MIGRATIONS",
            {2: migration}
        ):
            with self.assertRaises(sqlite3.Error):
                migrate_database(self.path)

        self.assertEqual(self.version(), 1)

        backups = list(
            self.path.parent.glob("*.bak")
        )

        self.assertEqual(len(backups), 1)
        self.assertEqual(self.version(backups[0]), 1)

    def test_post_migration_integrity(self):
        migrate_database(self.path)

        with closing(sqlite3.connect(self.path)) as db, db:
            validate_database(db)

    def test_nonsequential_migration_rejected(self):
        with closing(sqlite3.connect(self.path)) as db, db:
            with self.assertRaises(RuntimeError):
                apply_migration(
                    db,
                    3,
                    DB_DIR / "migrations/002_activity.sql"
                )

    def test_activity_tables_created(self):
        migrate_database(self.path)

        with closing(sqlite3.connect(self.path)) as db, db:
            count = db.execute("""
                SELECT COUNT(*) FROM sqlite_master
                WHERE type = 'table'
                  AND name = 'pump_activity'
            """).fetchone()[0]

            self.assertEqual(count, 1)


    def test_new_database_uses_latest_schema(self):
        from monitor.db.initialize import (
            initialize_database,
            connect_database,
            SCHEMA_VERSION
        )

        path = self.path.parent / "new.db"

        initialize_database(path)

        with closing(connect_database(path)) as db:
            self.assertEqual(
                database_version(db),
                SCHEMA_VERSION
            )

            self.assertEqual(
                db.execute("""
                    SELECT COUNT(*)
                    FROM pump_activity
                """).fetchone()[0],
                0
            )

        self.assertEqual(
            list(path.parent.glob("new.db*.bak")),
            []
        )

    def test_old_database_connection_rejected(self):
        from monitor.db.initialize import connect_database

        with self.assertRaises(RuntimeError):
            connect_database(self.path)

    def test_migrated_database_connection_accepted(self):
        from monitor.db.initialize import connect_database

        migrate_database(self.path)

        with closing(connect_database(self.path)) as db:
            self.assertEqual(
                database_version(db),
                2
            )

            self.assertEqual(
                db.execute("""
                    SELECT cycle_count
                    FROM water_samples
                """).fetchone()[0],
                32374
            )


if __name__ == "__main__":
    unittest.main()
