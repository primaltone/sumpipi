"""Mergeable statistics regression tests."""

import random
import unittest

from monitor.summary.statistics import Statistics


def summarize(samples):
    result = Statistics()

    for timestamp, value in samples:
        result.add(timestamp, value)

    return result


class StatisticsTests(unittest.TestCase):

    def test_empty(self):
        result = Statistics()

        self.assertEqual(result.count, 0)
        self.assertEqual(result.total, 0)
        self.assertIsNone(result.average)
        self.assertIsNone(result.minimum)
        self.assertIsNone(result.largest_gap)

    def test_single_observation(self):
        result = summarize([(100, 725)])

        self.assertEqual(result.count, 1)
        self.assertEqual(result.average, 725)
        self.assertEqual(result.minimum, 725)
        self.assertEqual(result.maximum, 725)
        self.assertEqual(result.first_epoch, 100)
        self.assertEqual(result.last_epoch, 100)
        self.assertIsNone(result.largest_gap)

    def test_multiple_observations(self):
        result = summarize([
            (100, 725),
            (101, 578),
            (105, 810),
        ])

        self.assertEqual(result.count, 3)
        self.assertEqual(result.total, 2113)
        self.assertEqual(result.minimum, 578)
        self.assertEqual(result.maximum, 810)
        self.assertEqual(result.first_value, 725)
        self.assertEqual(result.last_value, 810)
        self.assertEqual(result.largest_gap, 4)

    def test_duplicate_timestamps(self):
        result = summarize([
            (100, 725),
            (100, 750),
        ])

        self.assertEqual(result.count, 2)
        self.assertEqual(result.largest_gap, 0)

    def test_negative_values(self):
        result = summarize([
            (100, -25),
            (101, 25),
        ])

        self.assertEqual(result.total, 0)
        self.assertEqual(result.minimum, -25)
        self.assertEqual(result.average, 0)

    def test_weighted_average(self):
        first = summarize([(100, 100)])
        second = summarize([
            (101, 200),
            (102, 200),
            (103, 200),
        ])

        first.merge(second)

        self.assertEqual(first.average, 175)
        self.assertEqual(first.count, 4)

    def test_cross_boundary_gap(self):
        first = summarize([
            (100, 700),
            (101, 710),
        ])

        second = summarize([
            (200, 720),
            (201, 730),
        ])

        first.merge(second)

        self.assertEqual(first.largest_gap, 99)

    def test_merge_into_empty(self):
        first = Statistics()
        second = summarize([(100, 725)])

        first.merge(second)

        self.assertEqual(first, second)

        second.add(101, 800)

        self.assertEqual(first.count, 1)

    def test_merge_empty(self):
        first = summarize([(100, 725)])
        expected = summarize([(100, 725)])

        first.merge(Statistics())

        self.assertEqual(first, expected)

    def test_out_of_order_observation(self):
        result = summarize([(100, 725)])

        with self.assertRaises(ValueError):
            result.add(99, 700)

    def test_out_of_order_merge(self):
        first = summarize([(200, 725)])
        second = summarize([(100, 700)])

        with self.assertRaises(ValueError):
            first.merge(second)

    def test_self_merge(self):
        result = summarize([(100, 725)])

        with self.assertRaises(ValueError):
            result.merge(result)

    def test_invalid_types(self):
        for timestamp, value in (
            (True, 725),
            (100, True),
            (100.5, 725),
            (100, 725.5),
        ):
            with self.subTest(timestamp=timestamp, value=value):
                with self.assertRaises(ValueError):
                    Statistics().add(timestamp, value)

    def test_randomized_merge_equivalence(self):
        rng = random.Random(20261201)

        samples = []
        timestamp = 100

        for _ in range(10000):
            timestamp += rng.randint(0, 10)

            samples.append((
                timestamp,
                rng.randint(-100, 3500),
            ))

        expected = summarize(samples)

        for chunk_size in (1, 7, 60, 137, 1000):
            with self.subTest(chunk_size=chunk_size):
                result = Statistics()

                for offset in range(
                    0, len(samples), chunk_size
                ):
                    result.merge(summarize(
                        samples[offset:offset + chunk_size]
                    ))

                self.assertEqual(result, expected)


if __name__ == "__main__":
    unittest.main()
