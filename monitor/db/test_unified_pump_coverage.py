import sqlite3
import unittest

from monitor.db.unified_pump_coverage import (
    CoverageReader,
    combine_coverage,
    recent_coverage,
    rejected_water_spans,
    CUTOFF,
)
from monitor.db.pump_coverage_reader import evaluate_coverage
from monitor.db.recent_pump_coverage import update_with_recovery
from monitor.db.test_recent_pump import PersistenceTests


class UnifiedCoverageTests(unittest.TestCase):

    def test_rejected_water_offsets_exclude_reversed_span(self):
        db = sqlite3.connect(":memory:")
        self.addCleanup(db.close)
        db.executescript("""
            CREATE TABLE source_files (id INTEGER, sensor_type TEXT);
            CREATE TABLE water_samples (
                source_file_id INTEGER, source_offset INTEGER,
                timestamp_utc INTEGER
            );
            CREATE TABLE import_errors (
                source_file_id INTEGER, source_offset INTEGER
            );
            INSERT INTO source_files VALUES (1, 'water'), (2, 'environment');
            INSERT INTO water_samples VALUES (1, 10, 25), (1, 30, 15),
                (2, 10, 45), (2, 30, 50);
            INSERT INTO import_errors VALUES (1, 20), (2, 20);
        """)
        self.assertEqual(list(rejected_water_spans(db)), [(15, 26)])

    def test_indexed_evaluation_matches_reference(self):
        intervals = [(0,5),(5,10),(15,25),(30,50)]
        reader = CoverageReader(intervals)

        for start in range(-5,55):
            for end in range(start+1,56):
                self.assertEqual(
                    reader.evaluate(start,end),
                    evaluate_coverage(intervals,start,end)
                )

    def test_boundary_not_invented(self):
        reader = combine_coverage(
            [(CUTOFF-100,CUTOFF-1)],
            [(CUTOFF,CUTOFF+100)]
        )

        result = reader.evaluate(CUTOFF-10,CUTOFF+10)

        self.assertEqual(result["covered_seconds"],19)
        self.assertEqual(result["coverage_status"],"partial")

    def test_future_unknown(self):
        reader = CoverageReader([(0,10)])
        self.assertEqual(
            reader.evaluate(10,20)["coverage_status"],
            "unknown"
        )

    def test_invalid_intervals(self):
        with self.assertRaises(ValueError):
            CoverageReader([(0,10),(5,20)])

    def test_touching_barrier(self):
        reader = CoverageReader([(0,10),(10,20)])
        self.assertEqual(
            reader.evaluate(0,20)["coverage_status"],
            "partial"
        )

    def test_invalid_archive_boundary(self):
        with self.assertRaises(ValueError):
            combine_coverage([(CUTOFF-5,CUTOFF)],[])

    def test_invalid_recent_boundary(self):
        with self.assertRaises(ValueError):
            combine_coverage([],[(CUTOFF-1,CUTOFF+5)])


class RecentCoveragePersistenceTests(unittest.TestCase):

    def setUp(self):
        self.fixture = PersistenceTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.db = self.fixture.db
        self.baseline = self.fixture.baseline

    def update(self):
        from monitor.db.recent_pump import reconstruct_with_recovery
        reconstruct_with_recovery(self.db, self.baseline)
        return update_with_recovery(self.db,self.baseline)

    def intervals(self):
        return [tuple(row) for row in self.db.execute("""
            SELECT start_epoch,end_epoch
            FROM recent_pump_coverage ORDER BY id
        """)]

    def test_checkpoint_stale(self):
        self.fixture.append(1,100,500000)
        self.fixture.append(2,100,500000)
        self.update()

        self.assertEqual(
            recent_coverage(self.db),
            [(CUTOFF+5,CUTOFF+10)]
        )

        self.fixture.append(3,100,500000)

        with self.assertRaises(RuntimeError):
            recent_coverage(self.db)

        self.update()

        self.assertEqual(
            recent_coverage(self.db),
            [(CUTOFF+5,CUTOFF+15)]
        )

    def test_backward_timestamp_invalidates_existing_coverage(self):
        self.fixture.append(1, 100, 500000)
        self.fixture.append(2, 100, 500000)
        self.update()
        self.fixture.append(3, 100, 500000)
        with self.db:
            self.db.execute(
                "UPDATE water_samples SET timestamp_utc=? WHERE id=3",
                (CUTOFF + 8,),
            )
        self.update()

        self.assertEqual(recent_coverage(self.db), [(CUTOFF + 5, CUTOFF + 8)])

    def test_interrupted_transaction(self):
        self.fixture.append(1,100,500000)
        self.fixture.append(2,100,500000)
        self.update()

        original = self.intervals()

        checkpoint = tuple(self.db.execute("""
            SELECT * FROM recent_coverage_checkpoint
        """).fetchone())

        self.fixture.append(3,100,500000)

        with self.assertRaises(InterruptedError):
            update_with_recovery(
                self.db,self.baseline,
                should_stop=lambda: True
            )

        self.assertEqual(self.intervals(),original)

        self.assertEqual(
            tuple(self.db.execute("""
                SELECT * FROM recent_coverage_checkpoint
            """).fetchone()),
            checkpoint
        )

        self.update()

        self.assertEqual(
            self.intervals(),
            [(CUTOFF+5,CUTOFF+15)]
        )

    def test_late_observation_replay(self):
        self.fixture.append(1,100,500000)
        self.fixture.append(3,100,500000)
        self.update()

        self.fixture.append(2,100,500000)
        self.update()

        self.assertEqual(
            self.intervals(),
            [(CUTOFF+5,CUTOFF+15)]
        )

        self.assertEqual(
            recent_coverage(self.db),
            self.intervals()
        )

        self.assertEqual(
            update_with_recovery(self.db,self.baseline),0
        )


if __name__ == "__main__":
    unittest.main()
