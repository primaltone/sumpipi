"""Persistent historical resolution tests."""

from pathlib import Path
from tempfile import TemporaryDirectory
import hashlib
import unittest

from monitor.db.initialize import (
    initialize_database,
    connect_database,
)

from monitor.db.discovery import discover_files
from monitor.db.importer import import_source

from monitor.db.activity_writer import (
    reconstruct_database,
)

from monitor.db.resolutions import (
    load_resolutions,
    ResolutionError,
)


class ResolutionTests(unittest.TestCase):

    def setUp(self):

        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)

        self.root = Path(temp.name)
        self.logs = self.root / "logs"

        self.relative = "2020-01-01/sump_distance.txt"

        self.path = self.logs / self.relative
        self.path.parent.mkdir(parents=True)

        pairs = [
            (100, "700.00"),
            (101, "707.00"),
            (0, "0.00"),
            (1, "7.00"),
            (2, "14.00"),
        ]

        self.records = [
            (
                f'2020-01-01 00:00:{i * 5:02d} '
                f'water height: 10.48" '
                f'sump run time: {runtime}s '
                f'sump cycles: {cycles}\n'
            ).encode("ascii")
            for i, (cycles, runtime) in enumerate(pairs)
        ]

        self.path.write_bytes(b"".join(self.records))

        self.database = self.root / "test.db"

        initialize_database(self.database)

        self.db = connect_database(
            self.database,
            readonly=False
        )

        self.addCleanup(self.db.close)

        self.entry = {
            "id": "TEST-RESET",
            "action": "confirm_permanent_reset",
            "source_path": self.relative,
            "source_line": 3,
            "source_offset": sum(
                map(len, self.records[:2])
            ),
            "record_sha256": hashlib.sha256(
                self.records[2]
            ).hexdigest(),
            "timestamp_raw": "2020-01-01 00:00:10",
            "previous_cycles": 101,
            "previous_runtime_ms": 707000,
            "current_cycles": 0,
            "current_runtime_ms": 0,
            "reason": "Synthetic permanent reset test",
        }

    def load(self):

        sources = discover_files(self.logs)

        self.assertEqual(len(sources), 1)

        result = import_source(
            self.db,
            sources[0]
        )

        self.assertEqual(result.status, "complete")
        self.assertEqual(result.records, 5)
        self.assertEqual(result.invalid_records, 0)

    def reconstruct(self):

        return reconstruct_database(
            self.db,
            resolutions={
                (
                    self.entry["source_path"],
                    self.entry["source_offset"]
                ): self.entry
            },
            log_root=self.logs
        )

    def count(self, table):

        return self.db.execute(
            f"SELECT COUNT(*) FROM {table}"
        ).fetchone()[0]

    def test_real_configuration_loads(self):

        resolutions = load_resolutions()

        self.assertIn(
            (
                "2020-04-13/sump_distance.txt",
                21380
            ),
            resolutions
        )

    def test_confirmed_reset(self):

        self.load()
        result = self.reconstruct()

        self.assertEqual(result.status, "complete")
        self.assertEqual(result.accepted_cycles, 3)
        self.assertEqual(result.accepted_runtime_ms, 21000)
        self.assertEqual(result.provisional_cycles, 0)
        self.assertEqual(result.segments, 2)
        self.assertEqual(result.discontinuities, 1)

        self.assertEqual(
            self.count("counter_resolutions"), 1
        )

        self.assertEqual(
            self.count("applied_counter_resolutions"), 1
        )

        statuses = [
            row[0] for row in self.db.execute("""
                SELECT status
                FROM counter_segments
                ORDER BY segment_number
            """)
        ]

        self.assertEqual(
            statuses,
            ["initial", "confirmed"]
        )

    def test_repeat_reconstruction(self):

        self.load()

        first = self.reconstruct()
        second = self.reconstruct()

        self.assertNotEqual(first.run_id, second.run_id)

        self.assertEqual(
            self.count("counter_resolutions"), 1
        )

        self.assertEqual(
            self.count("applied_counter_resolutions"), 2
        )

        self.assertEqual(first.accepted_cycles, 3)
        self.assertEqual(second.accepted_cycles, 3)

    def test_missing_resolution(self):

        self.load()

        result = reconstruct_database(self.db)

        self.assertEqual(result.status, "partial")
        self.assertEqual(result.accepted_cycles, 1)
        self.assertEqual(result.provisional_cycles, 2)

    def test_deferred_resolution(self):

        result = self.reconstruct()

        self.assertEqual(result.status, "partial")

        self.assertEqual(
            self.count("counter_resolutions"), 0
        )

    def assert_rejected(self):

        with self.assertRaises(ResolutionError):
            self.reconstruct()

        for table in (
            "reconstruction_runs",
            "counter_segments",
            "pump_activity",
            "counter_discontinuities",
            "counter_resolutions",
            "applied_counter_resolutions"
        ):
            self.assertEqual(self.count(table), 0)

        self.assertEqual(
            self.count("water_samples"), 5
        )

        self.assertFalse(self.db.in_transaction)

    def test_wrong_previous_counter(self):

        self.load()
        self.entry["previous_cycles"] = 102
        self.assert_rejected()

    def test_wrong_previous_runtime(self):

        self.load()
        self.entry["previous_runtime_ms"] = 708000
        self.assert_rejected()

    def test_wrong_current_counter(self):

        self.load()
        self.entry["current_cycles"] = 1
        self.assert_rejected()

    def test_wrong_timestamp(self):

        self.load()

        self.entry["timestamp_raw"] = (
            "2020-01-01 00:00:11"
        )

        self.assert_rejected()

    def test_wrong_source_line(self):

        self.load()
        self.entry["source_line"] = 4
        self.assert_rejected()

    def test_wrong_source_offset(self):

        self.load()
        self.entry["source_offset"] += 1
        self.assert_rejected()

    def test_wrong_fingerprint(self):

        self.load()
        self.entry["record_sha256"] = "0" * 64
        self.assert_rejected()

    def test_modified_original_record(self):

        self.load()

        self.records[2] = self.records[2].replace(
            b"10.48", b"10.49"
        )

        self.path.write_bytes(
            b"".join(self.records)
        )

        self.assert_rejected()

    def test_conflicting_persisted_resolution(self):

        self.load()
        self.reconstruct()

        self.entry["reason"] = "Different reason"

        with self.assertRaises(ResolutionError):
            self.reconstruct()

        self.assertEqual(
            self.count("reconstruction_runs"), 1
        )

        self.assertEqual(
            self.count("counter_resolutions"), 1
        )

    def test_database_integrity(self):

        self.load()
        self.reconstruct()

        self.assertEqual(
            self.db.execute(
                "PRAGMA integrity_check"
            ).fetchone()[0],
            "ok"
        )

        self.assertEqual(
            self.db.execute(
                "PRAGMA foreign_key_check"
            ).fetchall(),
            []
        )


if __name__ == "__main__":
    unittest.main()
