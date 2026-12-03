"""Unit tests for pump observation coverage."""

import unittest

from monitor.db.pump_coverage import (
    Observation as O,
    CoverageInterval as I,
    CoverageBuilder,
    build_coverage,
)


class PumpCoverageTests(unittest.TestCase):

    def check(self, observations, expected):
        self.assertEqual(
            list(build_coverage(observations)), expected
        )

    def test_empty(self):
        self.check([], [])

    def test_single_observation(self):
        self.check([O(0, 10, 100)], [])

    def test_inactivity(self):
        self.check(
            [O(t, 10, 100) for t in range(0, 31, 5)],
            [I(0, 30)]
        )

    def test_activity(self):
        self.check(
            [O(0, 10, 100), O(5, 11, 200),
             O(10, 11, 200)],
            [I(0, 10)]
        )

    def test_gap(self):
        self.check(
            [O(t, 10, 100) for t in (0, 5, 20, 25)],
            [I(0, 5), I(20, 25)]
        )

    def test_gap_threshold(self):
        self.check(
            [O(t, 10, 100) for t in (0, 10, 20)],
            [I(0, 20)]
        )

    def test_reset(self):
        self.check(
            [O(0, 10, 100), O(5, 10, 100),
             O(10, 0, 0), O(15, 0, 0)],
            [I(0, 5), I(10, 15)]
        )

    def test_explicit_discontinuity(self):
        self.check(
            [O(0, 10, 100), O(5, 10, 100),
             O(10, 10, 100, discontinuity=True),
             O(15, 10, 100)],
            [I(0, 5), I(10, 15)]
        )

    def test_untrusted_observation(self):
        self.check(
            [O(0, 10, 100), O(5, 10, 100),
             O(10, 10, 100, trusted=False),
             O(15, 10, 100), O(20, 10, 100)],
            [I(0, 5), I(15, 20)]
        )

    def test_unresolved_timestamp(self):
        self.check(
            [O(0, 10, 100), O(5, 10, 100),
             O(None, 10, 100),
             O(15, 10, 100), O(20, 10, 100)],
            [I(0, 5), I(15, 20)]
        )

    def test_missing_counter(self):
        self.check(
            [O(0, 10, 100), O(5, 10, 100),
             O(10, None, 100),
             O(15, 10, 100), O(20, 10, 100)],
            [I(0, 5), I(15, 20)]
        )

    def test_negative_counter(self):
        self.check(
            [O(0, 10, 100), O(5, 10, 100),
             O(10, -1, 100),
             O(15, 10, 100), O(20, 10, 100)],
            [I(0, 5), I(15, 20)]
        )

    def test_inconsistent_increment(self):
        self.check(
            [O(0, 10, 100), O(5, 10, 100),
             O(10, 11, 100), O(15, 11, 100)],
            [I(0, 5), I(10, 15)]
        )

    def test_duplicate_observation(self):
        self.check(
            [O(0, 10, 100), O(5, 10, 100),
             O(5, 10, 100), O(10, 10, 100)],
            [I(0, 10)]
        )

    def test_conflicting_duplicate(self):
        self.check(
            [O(0, 10, 100), O(5, 10, 100),
             O(5, 11, 200), O(10, 11, 200)],
            [I(0, 5), I(5, 10)]
        )

    def test_out_of_order(self):
        self.check(
            [O(0, 10, 100), O(5, 10, 100),
             O(3, 10, 100), O(8, 10, 100)],
            [I(0, 5), I(3, 8)]
        )

    def test_archive_recent_transition(self):
        self.check(
            [O(98, 10, 100), O(99, 10, 100),
             O(100, 10, 100), O(105, 10, 100)],
            [I(98, 105)]
        )

    def test_finish_is_idempotent(self):
        builder = CoverageBuilder()
        builder.feed(O(0, 10, 100))
        builder.feed(O(5, 10, 100))
        self.assertEqual(builder.finish(), I(0, 5))
        self.assertIsNone(builder.finish())


if __name__ == "__main__":
    unittest.main()
