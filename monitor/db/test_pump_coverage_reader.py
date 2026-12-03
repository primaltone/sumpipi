import unittest

from monitor.db.pump_coverage_reader import (
    normalize_coverage as normalize,
    evaluate_coverage as evaluate,
)


class CoverageReaderTests(unittest.TestCase):

    def test_empty(self):
        self.assertEqual(normalize([]), [])
        self.assertEqual(
            evaluate([], 0, 10)["coverage_status"],
            "unknown"
        )

    def test_continuous(self):
        self.assertEqual(normalize([(0, 20)]), [(0, 20)])
        self.assertEqual(
            evaluate([(0, 20)], 5, 15)["coverage_status"],
            "complete"
        )

    def test_overlap(self):
        self.assertEqual(
            normalize([(0, 10), (5, 15)]),
            [(0, 5), (10, 15)]
        )

    def test_nested_overlap(self):
        self.assertEqual(
            normalize([(0, 20), (5, 10)]),
            [(0, 5), (10, 20)]
        )

    def test_duplicate_interval(self):
        self.assertEqual(
            normalize([(0, 10), (0, 10)]), []
        )

    def test_touching_barrier(self):
        intervals = normalize([(0, 5), (5, 10)])
        self.assertEqual(intervals, [(0, 5), (5, 10)])
        result = evaluate(intervals, 0, 10)
        self.assertEqual(result["covered_seconds"], 10)
        self.assertEqual(result["coverage_status"], "partial")

    def test_gap(self):
        result = evaluate([(0, 5), (10, 15)], 0, 15)
        self.assertEqual(result["covered_seconds"], 10)
        self.assertEqual(result["coverage_status"], "partial")

    def test_exclusion(self):
        self.assertEqual(
            normalize([(0, 20)], [(5, 15)]),
            [(0, 5), (15, 20)]
        )

    def test_overlapping_exclusions(self):
        self.assertEqual(
            normalize([(0, 20)], [(5, 12), (8, 15)]),
            [(0, 5), (15, 20)]
        )

    def test_outside_exclusion(self):
        self.assertEqual(
            normalize([(0, 10)], [(20, 30)]),
            [(0, 10)]
        )

    def test_clipped_query(self):
        result = evaluate([(0, 10)], 5, 15)
        self.assertEqual(result["covered_seconds"], 5)
        self.assertEqual(result["coverage_status"], "partial")

    def test_invalid_interval(self):
        with self.assertRaises(ValueError):
            normalize([(10, 5)])

    def test_invalid_query(self):
        with self.assertRaises(ValueError):
            evaluate([], 10, 10)

    def test_unnormalized_input(self):
        with self.assertRaises(ValueError):
            evaluate([(0, 10), (5, 15)], 0, 15)


if __name__ == "__main__":
    unittest.main()
