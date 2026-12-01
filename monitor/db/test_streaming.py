"""Regression tests for indexed reconstruction streaming."""

import unittest

from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory

from monitor.db.initialize import (
    initialize_database,
    connect_database,
)

from monitor.db.activity_writer import (
    iter_water_observations,
    reconstruct_database,
)


class StreamingTests(unittest.TestCase):

    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)

        path = Path(temp.name) / "streaming.db"

        initialize_database(path)

        self.db = connect_database(
            path, readonly=False
        )

        self.addCleanup(self.db.close)

    def add_source(self, date, pairs, *,
                   status="complete"):

        cursor = self.db.execute("""
            INSERT INTO source_files (
                relative_path,
                sensor_type,
                log_date,
                size_bytes,
                mtime_ns,
                imported_lines,
                valid_records,
                import_status
            )
            VALUES (?, 'water', ?, 100000, 1, ?, ?, ?)
        """, (
            f"{date}/sump_distance.txt",
            date,
            len(pairs),
            len(pairs),
            status,
        ))

        source_id = cursor.lastrowid

        # Deliberately insert observations in reverse order.
        for index in reversed(range(len(pairs))):

            cycles, runtime = pairs[index]

            timestamp = (
                f"{date} 00:00:{index:02d}"
            )

            self.db.execute("""
                INSERT INTO water_samples (
                    source_file_id,
                    source_offset,
                    source_line,
                    timestamp_raw,
                    timestamp_local,
                    timestamp_utc,
                    time_quality,
                    water_height_centi_in,
                    runtime_ms,
                    cycle_count
                )
                VALUES (
                    ?, ?, ?, ?, ?,
                    strftime('%s', ?),
                    'resolved', 1048, ?, ?
                )
            """, (
                source_id,
                index * 100,
                index + 1,
                timestamp,
                timestamp,
                timestamp,
                runtime,
                cycles,
            ))

        self.db.commit()

    def sources(self):
        return self.db.execute("""
            SELECT id, import_status
            FROM source_files
            WHERE sensor_type = 'water'
            ORDER BY log_date, relative_path
        """).fetchall()

    def legacy_rows(self):
        return self.db.execute("""
            SELECT
                w.*,
                s.relative_path,
                s.imported_lines
            FROM source_files AS s
            JOIN water_samples AS w
                ON w.source_file_id = s.id
            WHERE s.sensor_type = 'water'
              AND s.import_status = 'complete'
            ORDER BY
                s.log_date,
                s.relative_path,
                w.source_offset
        """)

    def test_exact_legacy_ordering(self):

        self.add_source(
            "2020-01-03",
            [(103, 721000), (104, 728000)]
        )

        self.add_source(
            "2020-01-01",
            [(100, 700000), (101, 707000)]
        )

        self.add_source(
            "2020-01-02",
            [(102, 714000)],
            status="partial",
        )

        expected = [
            dict(row) for row in self.legacy_rows()
        ]

        actual = [
            dict(row)
            for row in iter_water_observations(
                self.db, self.sources()
            )
        ]

        self.assertEqual(actual, expected)
        self.assertEqual(len(actual), 4)

        self.assertEqual(
            [row["cycle_count"] for row in actual],
            [100, 101, 103, 104]
        )

    def test_cross_source_counter_continuity(self):

        self.add_source(
            "2020-01-02",
            [(102, 714000), (103, 721000)]
        )

        self.add_source(
            "2020-01-01",
            [(100, 700000), (101, 707000)]
        )

        result = reconstruct_database(self.db)

        self.assertEqual(result.status, "complete")
        self.assertEqual(result.observations, 4)
        self.assertEqual(result.accepted_cycles, 3)
        self.assertEqual(result.accepted_runtime_ms, 21000)
        self.assertEqual(result.activity_records, 3)
        self.assertEqual(result.segments, 1)

    def test_incomplete_source_excluded(self):

        self.add_source(
            "2020-01-01",
            [(100, 700000), (101, 707000)]
        )

        self.add_source(
            "2020-01-02",
            [(102, 714000)],
            status="partial",
        )

        result = reconstruct_database(self.db)

        self.assertEqual(result.status, "partial")
        self.assertEqual(result.observations, 2)
        self.assertEqual(result.accepted_cycles, 1)

    def test_empty_source(self):

        self.add_source("2020-01-01", [])

        self.add_source(
            "2020-01-02",
            [(100, 700000), (101, 707000)]
        )

        result = reconstruct_database(self.db)

        self.assertEqual(result.observations, 2)
        self.assertEqual(result.accepted_cycles, 1)

    def test_reset_across_source_boundary(self):

        self.add_source(
            "2020-01-01",
            [(100, 700000), (101, 707000)]
        )

        self.add_source(
            "2020-01-02",
            [(0, 0), (1, 7000), (2, 14000)]
        )

        result = reconstruct_database(self.db)

        self.assertEqual(result.status, "partial")
        self.assertEqual(result.accepted_cycles, 1)
        self.assertEqual(result.provisional_cycles, 2)
        self.assertEqual(result.discontinuities, 1)
        self.assertEqual(result.segments, 2)


if __name__ == "__main__":
    unittest.main()
