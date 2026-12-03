"""Regression tests for persistent pump reconstruction."""

import json
import sqlite3
import unittest

from monitor.db.counters import CounterSample
from monitor.db.reconstruction import CounterReconstructor
from monitor.db.recent_pump import (
    encode_state,
    decode_state,
    process_sample,
    reconstruct_recent,
    reconstruct_with_recovery,
    replay_recent,
)


def sample(cycles, runtime, line, day="2026-12-01"):
    return CounterSample(
        cycles=cycles,
        runtime_ms=runtime,
        timestamp_utc=1796101200 + line * 5,
        source_path=f"{day}/sump_distance.txt",
        source_line=line,
        source_offset=line * 100,
    )


class RecentPumpTests(unittest.TestCase):

    def setUp(self):
        self.engine = CounterReconstructor()
        self.engine.observe(sample(100, 500000, 1))

    def observe(self, cycles, runtime, line):
        return process_sample(
            self.engine,
            sample(cycles, runtime, line),
        )

    def restart(self):
        self.engine = decode_state(
            encode_state(self.engine)
        )

    def test_single_cycle(self):
        result = self.observe(101, 507000, 2)
        self.assertEqual(result.added_cycles, 1)
        self.assertEqual(result.added_runtime_ms, 7000)

    def test_multiple_cycles(self):
        result = self.observe(103, 521000, 2)
        self.assertEqual(result.added_cycles, 3)
        self.assertEqual(result.added_runtime_ms, 21000)

    def test_unchanged(self):
        result = self.observe(100, 500000, 2)
        self.assertEqual(result.added_cycles, 0)

    def test_restart_preserves_totals(self):
        self.observe(101, 507000, 2)
        self.restart()
        self.observe(102, 515000, 3)

        self.assertEqual(self.engine.total_cycles, 2)
        self.assertEqual(self.engine.total_runtime_ms, 15000)

    def test_reset_restoration(self):
        self.observe(0, 0, 2)
        self.restart()
        result = self.observe(100, 500000, 3)

        self.assertEqual(result.kind.value, "restoration")
        self.assertEqual(result.added_cycles, 0)
        self.assertIsNone(self.engine.reset_anchor)

    def test_pending_reset_activity(self):
        self.observe(0, 0, 2)
        self.restart()
        result = self.observe(1, 7000, 3)

        self.assertIn(
            "post_reset_activity_candidate",
            result.flags,
        )

    def test_suspension_persists(self):
        self.observe(99, 490000, 2)
        self.restart()
        result = self.observe(100, 497000, 3)

        self.assertTrue(self.engine.suspended)
        self.assertEqual(result.added_cycles, 0)

    def test_late_source_rejected(self):
        self.observe(101, 507000, 3)

        with self.assertRaises(RuntimeError):
            self.observe(100, 500000, 2)

    def test_midnight_rotation(self):
        result = process_sample(
            self.engine,
            sample(101, 507000, 1, "2026-12-02"),
        )

        self.assertEqual(result.added_cycles, 1)

    def test_source_gap(self):
        result = self.observe(101, 507000, 4)

        self.assertIn("source_gap", result.flags)
        self.assertIn(
            "activity_across_source_gap",
            result.flags,
        )

    def test_checkpoint_version_rejected(self):
        state = json.loads(encode_state(self.engine))
        state["state_version"] = 999

        with self.assertRaises(RuntimeError):
            decode_state(json.dumps(state))


class PersistenceTests(unittest.TestCase):

    def setUp(self):
        self.db = sqlite3.connect(":memory:")
        self.db.row_factory = sqlite3.Row
        self.db.execute("PRAGMA foreign_keys=ON")
        self.addCleanup(self.db.close)

        self.db.executescript("""
            CREATE TABLE source_files (
                id INTEGER PRIMARY KEY,
                relative_path TEXT NOT NULL,
                imported_lines INTEGER NOT NULL DEFAULT 0,
                sensor_type TEXT NOT NULL DEFAULT 'water'
            );

            CREATE TABLE water_samples (
                id INTEGER PRIMARY KEY,
                source_file_id INTEGER NOT NULL,
                source_line INTEGER NOT NULL,
                source_offset INTEGER NOT NULL,
                timestamp_utc INTEGER,
                timestamp_raw TEXT NOT NULL,
                time_quality TEXT NOT NULL,
                cycle_count INTEGER,
                cycles_overflow_text TEXT,
                runtime_ms INTEGER,
                runtime_overflow_text TEXT
            );

            INSERT INTO source_files (id, relative_path) VALUES
                (1, '2026-12-01/sump_distance.txt');
        """)

        self.baseline = sample(
            100, 500000, 1, "2026-11-30"
        )

    def append(self, line, cycles, runtime):
        with self.db:
            self.db.execute("""
                INSERT INTO water_samples (
                    source_file_id,
                    source_line,
                    source_offset,
                    timestamp_utc,
                    timestamp_raw,
                    time_quality,
                    cycle_count,
                    runtime_ms
                ) VALUES (1, ?, ?, ?, '', 'resolved', ?, ?)
            """, (
                line, line * 100,
                1796101200 + line * 5,
                cycles, runtime,
            ))

    def run_reconstruction(self, **kwargs):
        return reconstruct_recent(
            self.db, self.baseline, **kwargs
        )

    def totals(self):
        return tuple(self.db.execute("""
            SELECT COUNT(*),
                   COALESCE(SUM(cycle_count), 0),
                   COALESCE(SUM(runtime_ms), 0)
            FROM recent_pump_activity
        """).fetchone())

    def test_repeated_execution(self):
        self.append(1, 101, 507000)
        self.assertEqual(self.run_reconstruction(), 1)
        self.assertEqual(self.run_reconstruction(), 0)
        self.assertEqual(self.totals(), (1, 1, 7000))

    def test_incremental_append(self):
        self.append(1, 101, 507000)
        self.run_reconstruction()

        self.append(2, 103, 521000)
        self.assertEqual(self.run_reconstruction(), 1)
        self.assertEqual(self.totals(), (2, 3, 21000))

    def test_batch_boundaries(self):
        for line in range(1, 6):
            self.append(
                line, 100 + line, 500000 + line * 7000
            )

        self.assertEqual(
            self.run_reconstruction(batch_size=2), 5
        )
        self.assertEqual(self.totals(), (5, 5, 35000))

    def test_transaction_rollback(self):
        self.append(1, 101, 507000)
        self.run_reconstruction()

        self.append(2, 102, 514000)
        self.append(3, 103, 521000)

        self.db.execute("""
            CREATE TRIGGER reject_activity
            BEFORE INSERT ON recent_pump_activity
            WHEN NEW.sample_id = 3
            BEGIN
                SELECT RAISE(ABORT, 'Injected failure');
            END
        """)

        with self.assertRaises(sqlite3.IntegrityError):
            self.run_reconstruction()

        self.assertEqual(self.totals(), (1, 1, 7000))

        checkpoint = self.db.execute("""
            SELECT last_sample_id
            FROM recent_pump_checkpoint
        """).fetchone()[0]

        self.assertEqual(checkpoint, 1)

        self.db.execute("DROP TRIGGER reject_activity")

        self.assertEqual(self.run_reconstruction(), 2)
        self.assertEqual(self.totals(), (3, 3, 21000))

    def test_late_observation_rolls_back(self):
        self.append(2, 101, 507000)
        self.run_reconstruction()

        self.append(1, 100, 500000)

        with self.assertRaises(RuntimeError):
            self.run_reconstruction()

        self.assertEqual(self.totals(), (1, 1, 7000))

    def test_provisional_activity(self):
        self.append(1, 0, 0)
        self.run_reconstruction()

        self.append(2, 1, 7000)
        self.run_reconstruction()

        status = self.db.execute("""
            SELECT status FROM recent_pump_activity
        """).fetchone()[0]

        self.assertEqual(status, "provisional")

    def test_empty_database(self):
        self.assertEqual(self.run_reconstruction(), 0)
        self.assertEqual(self.totals(), (0, 0, 0))



class RecoveryTests(PersistenceTests):

    def test_automatic_ordered_recovery(self):
        self.append(2, 102, 514000)
        self.run_reconstruction()

        self.append(1, 101, 507000)

        reconstruct_with_recovery(
            self.db, self.baseline
        )

        self.assertEqual(self.totals(), (2, 2, 14000))

        self.assertEqual(
            reconstruct_with_recovery(
                self.db, self.baseline
            ), 0
        )

    def test_recovery_then_append(self):
        self.append(2, 102, 514000)
        self.run_reconstruction()
        self.append(1, 101, 507000)

        reconstruct_with_recovery(
            self.db, self.baseline
        )

        self.append(3, 103, 521000)

        self.assertEqual(
            reconstruct_with_recovery(
                self.db, self.baseline
            ), 1
        )

        self.assertEqual(self.totals(), (3, 3, 21000))

    def test_replay_interruption(self):
        self.append(1, 101, 507000)
        self.run_reconstruction()

        with self.assertRaises(InterruptedError):
            replay_recent(
                self.db, self.baseline,
                should_stop=lambda: True,
            )

        self.assertEqual(self.totals(), (1, 1, 7000))

    def test_replay_transaction_failure(self):
        self.append(1, 101, 507000)
        self.run_reconstruction()

        self.db.execute("""
            CREATE TRIGGER reject_replay
            BEFORE INSERT ON recent_pump_activity
            BEGIN
                SELECT RAISE(ABORT, 'Injected failure');
            END
        """)

        with self.assertRaises(sqlite3.IntegrityError):
            replay_recent(self.db, self.baseline)

        self.assertEqual(self.totals(), (1, 1, 7000))


class CrossFileGapTests(unittest.TestCase):

    def check_gap(self, next_day, sources):
        engine = CounterReconstructor()
        engine.observe(sample(100, 500000, 10))

        result = process_sample(
            engine,
            sample(101, 507000, 1, next_day),
            sources=sources,
        )

        return "source_gap" in result.flags

    def test_complete_midnight(self):
        self.assertFalse(self.check_gap(
            "2026-12-02",
            {"2026-12-01/sump_distance.txt": 10},
        ))

    def test_missing_trailing_records(self):
        self.assertTrue(self.check_gap(
            "2026-12-02",
            {"2026-12-01/sump_distance.txt": 12},
        ))

    def test_missing_day(self):
        self.assertTrue(self.check_gap(
            "2026-12-03",
            {"2026-12-01/sump_distance.txt": 10},
        ))


if __name__ == "__main__":
    unittest.main()
