"""Tests for the archive/recent history boundary."""

import unittest
from unittest.mock import patch

from monitor.queries.database import QueryTimeoutError
from monitor.queries.history_partition import (
    ARCHIVE_END_EPOCH,
    HistoryPartition,
    partition_history,
    remaining_timeout,
)


class HistoryPartitionTests(unittest.TestCase):

    def test_production_cutoff(self):
        self.assertEqual(
            ARCHIVE_END_EPOCH, 1796101200
        )

    def test_archive_only(self):
        self.assertEqual(
            partition_history(10, 20, 30),
            (HistoryPartition("archive", 10, 20),),
        )

    def test_recent_only(self):
        self.assertEqual(
            partition_history(40, 50, 30),
            (HistoryPartition("recent", 40, 50),),
        )

    def test_crossing_boundary(self):
        self.assertEqual(
            partition_history(10, 50, 30),
            (
                HistoryPartition("archive", 10, 30),
                HistoryPartition("recent", 30, 50),
            ),
        )

    def test_end_at_cutoff(self):
        self.assertEqual(
            partition_history(10, 30, 30),
            (HistoryPartition("archive", 10, 30),),
        )

    def test_start_at_cutoff(self):
        self.assertEqual(
            partition_history(30, 50, 30),
            (HistoryPartition("recent", 30, 50),),
        )

    def test_empty_interval(self):
        with self.assertRaises(ValueError):
            partition_history(30, 30, 30)

    def test_reversed_interval(self):
        with self.assertRaises(ValueError):
            partition_history(50, 10, 30)

    def test_complete_coverage(self):
        for start in range(1, 40):
            for end in range(start + 1, 50):
                parts = partition_history(
                    start, end, 30
                )
                self.assertEqual(
                    parts[0].start_epoch, start
                )
                self.assertEqual(
                    parts[-1].end_epoch, end
                )
                self.assertEqual(
                    sum(
                        p.end_epoch - p.start_epoch
                        for p in parts
                    ),
                    end - start,
                )
                for left, right in zip(
                    parts, parts[1:]
                ):
                    self.assertEqual(
                        left.end_epoch,
                        right.start_epoch,
                    )

    @patch(
        "monitor.queries.history_partition.time.monotonic",
        return_value=100,
    )
    def test_remaining_timeout(self, clock):
        self.assertEqual(
            remaining_timeout(105), 5
        )

    @patch(
        "monitor.queries.history_partition.time.monotonic",
        return_value=100,
    )
    def test_expired_timeout(self, clock):
        with self.assertRaises(QueryTimeoutError):
            remaining_timeout(100)


if __name__ == "__main__":
    unittest.main()
