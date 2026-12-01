"""Shared historical writer lock regression tests."""

import subprocess
import sys
import unittest

from pathlib import Path
from tempfile import TemporaryDirectory

from monitor.db.initialize import initialize_database
from monitor.db.import_cli import (
    import_lock,
    ImportLockError,
)


class ReconstructionLockTests(unittest.TestCase):

    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)

        self.database = Path(temp.name) / "test.db"
        initialize_database(self.database)

        self.resolutions = (
            Path(temp.name) / "resolutions.json"
        )

        self.resolutions.write_text(
            '{"schema_version": 1, "resolutions": []}'
        )

    def execute(self, database=None):

        return subprocess.run(
            [
                sys.executable,
                "-m",
                "monitor.db.reconstruct_cli",
                "--database",
                str(database or self.database),
                "--resolutions",
                str(self.resolutions),
            ],
            capture_output=True,
            text=True,
            timeout=30,
        )

    def test_import_lock_blocks_reconstruction(self):

        with import_lock(self.database):
            result = self.execute()

        self.assertEqual(
            result.returncode, 75,
            result.stdout + result.stderr
        )

        self.assertIn(
            "database writer lock is held",
            result.stdout
        )

    def test_symlink_database_uses_same_lock(self):

        alias = self.database.parent / "alias.db"
        alias.symlink_to(self.database)

        with import_lock(self.database):
            result = self.execute(alias)

        self.assertEqual(
            result.returncode, 75,
            result.stdout + result.stderr
        )

    def test_reconstruction_after_lock_release(self):

        with import_lock(self.database):
            blocked = self.execute()

        self.assertEqual(blocked.returncode, 75)

        result = self.execute()

        # An empty database produces committed partial
        # reconstruction rather than a complete result.
        self.assertEqual(
            result.returncode, 2,
            result.stdout + result.stderr
        )

        self.assertIn(
            "Exclusive database lock acquired",
            result.stdout
        )

        self.assertIn(
            "Committed reconstruction result",
            result.stdout
        )

        # Reconstruction must release its lock.
        with import_lock(self.database):
            pass

    def test_nested_lock_rejected(self):

        with import_lock(self.database):
            with self.assertRaises(ImportLockError):
                with import_lock(self.database):
                    pass


if __name__ == "__main__":
    unittest.main()
