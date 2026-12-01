"""Regression tests for water-level alarm decisions."""

import unittest
from dataclasses import replace

from monitor.app.alarm_engine import (
    AlarmConfig,
    AlarmEngine,
    AlarmState,
    load_config,
)


class ConfigTests(unittest.TestCase):

    def test_default_configuration(self):
        cfg = load_config()
        self.assertEqual(cfg.high_water_in, 14.0)
        self.assertEqual(cfg.critical_water_in, 18.0)
        self.assertEqual(cfg.recovery_water_in, 13.5)

    def test_configurable_threshold(self):
        cfg = replace(AlarmConfig(), high_water_in=12.0)
        self.assertEqual(cfg.recovery_water_in, 11.5)

    def test_invalid_configuration(self):
        cases = [
            {"schema_version": 2},
            {"high_water_in": 0},
            {"high_water_in": 19},
            {"critical_water_in": 21},
            {"pit_depth_in": 10},
            {"high_water_samples": 1},
            {"critical_water_samples": 1},
            {"recovery_samples": 1},
            {"high_water_samples": 6.5},
            {"high_water_samples": True},
            {"high_water_seconds": 0},
            {"critical_water_seconds": -1},
            {"recovery_seconds": 0},
            {"recovery_hysteresis_in": 14},
            {"max_sample_gap_seconds": 0},
            {"repeat_seconds": 0},
            {"high_water_in": float("nan")},
            {"critical_water_in": float("inf")},
            {"high_water_in": "14"},
        ]

        for changes in cases:
            with self.subTest(changes=changes):
                with self.assertRaises(ValueError):
                    replace(AlarmConfig(), **changes)


class AlarmTests(unittest.TestCase):

    def setUp(self):
        self.engine = AlarmEngine(load_config())
        self.now = 0.0
        self.sample_id = 0

    def sample(self, height, fresh=True, step=1.0):
        self.now += step
        self.sample_id += 1

        return self.engine.evaluate(
            sample_id=self.sample_id,
            water_height_in=height,
            fresh=fresh,
            now=self.now,
        )

    def feed(self, height, count, step=1.0):
        events = []

        for _ in range(count):
            event = self.sample(height, step=step)
            if event:
                events.append(event.kind)

        return events

    def test_normal_operation(self):
        self.assertEqual(self.feed(10.5, 100), [])
        self.assertEqual(self.engine.state, AlarmState.NORMAL)

    def test_single_spikes(self):
        for height in (14, 15, 18, 21, 28.57, 34):
            with self.subTest(height=height):
                self.assertIsNone(self.sample(height))
                self.assertEqual(self.feed(10.5, 10), [])
                self.assertEqual(
                    self.engine.state, AlarmState.NORMAL
                )

    def test_two_critical_samples(self):
        self.assertEqual(self.feed(19, 2), [])
        self.assertEqual(self.feed(10.5, 10), [])

    def test_high_water_boundary(self):
        self.assertEqual(self.feed(13.99, 20), [])
        self.assertEqual(self.feed(14, 5), [])
        self.assertEqual(self.feed(14, 1), ["high_water"])

    def test_critical_water_boundary(self):
        self.assertEqual(self.feed(17.99, 6), ["high_water"])
        self.assertEqual(self.feed(18, 2), [])
        self.assertEqual(self.feed(18, 1), ["critical_water"])

    def test_direct_critical_alarm(self):
        self.assertEqual(self.feed(19, 3), ["critical_water"])
        self.assertEqual(self.engine.state, AlarmState.CRITICAL)

    def test_high_water_minimum_duration(self):
        self.assertEqual(self.feed(15, 6, step=0.5), [])
        self.assertEqual(
            self.feed(15, 5, step=0.5), ["high_water"]
        )

    def test_critical_minimum_duration(self):
        self.assertEqual(self.feed(19, 3, step=0.5), [])
        self.assertEqual(
            self.feed(19, 2, step=0.5), ["critical_water"]
        )

    def test_duplicate_sample(self):
        self.assertIsNone(self.sample(28.57))

        for _ in range(30):
            self.now += 1

            event = self.engine.evaluate(
                sample_id=self.sample_id,
                water_height_in=28.57,
                fresh=True,
                now=self.now,
            )

            self.assertIsNone(event)

        self.assertEqual(self.engine.state, AlarmState.NORMAL)

    def test_out_of_order_sample(self):
        self.assertIsNone(self.sample(19))

        for _ in range(10):
            self.now += 0.1

            event = self.engine.evaluate(
                sample_id=self.sample_id - 1,
                water_height_in=19,
                fresh=True,
                now=self.now,
            )

            self.assertIsNone(event)

        self.assertEqual(self.engine.state, AlarmState.NORMAL)

    def test_gap_interrupts_confirmation(self):
        self.assertEqual(self.feed(15, 5), [])
        self.assertIsNone(self.sample(15, step=4))
        self.assertEqual(self.feed(15, 4), [])
        self.assertEqual(self.feed(15, 1), ["high_water"])

    def test_maximum_gap_boundary(self):
        self.assertEqual(self.feed(15, 5), [])
        self.assertEqual(
            self.feed(15, 1, step=3), ["high_water"]
        )

    def test_stale_data_interrupts_confirmation(self):
        self.assertEqual(self.feed(15, 5), [])
        self.assertIsNone(self.sample(15, fresh=False))
        self.assertEqual(self.feed(15, 5), [])
        self.assertEqual(self.feed(15, 1), ["high_water"])

    def test_invalid_measurements(self):
        for height in (None, float("nan"), float("inf"), "19"):
            with self.subTest(height=height):
                self.assertEqual(self.feed(19, 2), [])
                self.assertIsNone(self.sample(height))
                self.assertEqual(self.feed(10.5, 2), [])

    def test_missing_sample_identifier(self):
        self.assertEqual(self.feed(19, 2), [])

        event = self.engine.evaluate(
            sample_id=None,
            water_height_in=19,
            fresh=True,
            now=self.now + 1,
        )

        self.assertIsNone(event)
        self.assertEqual(self.engine.state, AlarmState.NORMAL)

    def test_fluctuating_high_water(self):
        for _ in range(20):
            self.assertIsNone(self.sample(14.1))
            self.assertIsNone(self.sample(13.9))

        self.assertEqual(self.engine.state, AlarmState.NORMAL)

    def test_recovery_hysteresis(self):
        self.assertEqual(self.feed(15, 6), ["high_water"])
        self.assertEqual(self.feed(13.51, 20), [])
        self.assertEqual(self.engine.state, AlarmState.HIGH)
        self.assertEqual(self.feed(13.5, 10), [])
        self.assertEqual(self.feed(13.5, 1), ["recovery"])

    def test_recovery_interrupted(self):
        self.assertEqual(self.feed(15, 6), ["high_water"])
        self.assertEqual(self.feed(10.5, 10), [])
        self.assertIsNone(self.sample(13.6))
        self.assertEqual(self.feed(10.5, 10), [])
        self.assertEqual(self.feed(10.5, 1), ["recovery"])

    def test_stale_data_cannot_clear_alarm(self):
        self.assertEqual(self.feed(19, 3), ["critical_water"])

        for _ in range(30):
            self.assertIsNone(self.sample(10.5, fresh=False))

        self.assertEqual(self.engine.state, AlarmState.CRITICAL)

    def test_critical_alarm_latched(self):
        self.assertEqual(self.feed(19, 3), ["critical_water"])
        self.assertEqual(self.feed(15, 30), [])
        self.assertEqual(self.engine.state, AlarmState.CRITICAL)
        self.assertEqual(self.feed(10.5, 11), ["recovery"])

    def test_repeat_notification(self):
        self.assertEqual(self.feed(15, 6), ["high_water"])
        self.assertEqual(self.feed(15, 299), [])
        self.assertEqual(self.feed(15, 1), ["reminder"])
        self.assertEqual(self.feed(15, 299), [])
        self.assertEqual(self.feed(15, 1), ["reminder"])

    def test_no_reminder_in_hysteresis_band(self):
        self.assertEqual(self.feed(15, 6), ["high_water"])
        self.assertEqual(self.feed(13.8, 400), [])
        self.assertEqual(self.engine.state, AlarmState.HIGH)

    def test_escalation_does_not_wait_for_reminder(self):
        self.assertEqual(self.feed(15, 6), ["high_water"])
        self.assertEqual(self.feed(19, 3), ["critical_water"])

    def test_second_alarm_after_recovery(self):
        self.assertEqual(self.feed(15, 6), ["high_water"])
        self.assertEqual(self.feed(10.5, 11), ["recovery"])
        self.assertEqual(self.feed(15, 6), ["high_water"])

    def test_monotonic_clock_backward(self):
        self.sample(10.5)

        with self.assertRaises(ValueError):
            self.engine.evaluate(
                sample_id=100,
                water_height_in=19,
                fresh=True,
                now=self.now - 1,
            )

    def test_invalid_monotonic_clock(self):
        with self.assertRaises(ValueError):
            self.engine.evaluate(
                sample_id=1,
                water_height_in=19,
                fresh=True,
                now=float("nan"),
            )


if __name__ == "__main__":
    unittest.main()
