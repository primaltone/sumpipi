"""Sensor quality and water alarm integration tests."""

import unittest
from dataclasses import replace

from monitor.app.alarm_engine import (
    AlarmEngine,
    AlarmState,
    load_config,
)

from monitor.app.sensor_quality import (
    SensorQualityConfig,
    SensorQualityEngine,
    load_quality_config,
)


class QualityConfigTests(unittest.TestCase):

    def test_default_configuration(self):
        cfg = load_quality_config()
        self.assertEqual(cfg.suspect_water_height_in, 32)
        self.assertEqual(cfg.fault_samples, 6)
        self.assertEqual(cfg.fault_seconds, 5)
        self.assertEqual(cfg.recovery_samples, 11)
        self.assertEqual(cfg.recovery_seconds, 10)

    def test_configurable_threshold(self):
        cfg = replace(
            SensorQualityConfig(),
            suspect_water_height_in=31,
        )

        engine = SensorQualityEngine(cfg)

        result = engine.evaluate(
            sample_id=1,
            water_height_in=31,
            fresh=True,
            now=1.0,
        )

        self.assertEqual(result.quality, "suspect")

    def test_invalid_configuration(self):
        cases = [
            {"schema_version": 2},
            {"schema_version": True},
            {"suspect_water_height_in": 0},
            {"suspect_water_height_in": float("nan")},
            {"suspect_water_height_in": float("inf")},
            {"fault_samples": 1},
            {"fault_samples": True},
            {"fault_samples": 6.5},
            {"fault_seconds": 0},
            {"fault_seconds": -1},
            {"recovery_samples": 1},
            {"recovery_seconds": 0},
            {"max_sample_gap_seconds": 0},
            {"repeat_seconds": 0},
        ]

        for changes in cases:
            with self.subTest(changes=changes):
                with self.assertRaises(ValueError):
                    replace(SensorQualityConfig(), **changes)


class QualityTests(unittest.TestCase):

    def setUp(self):
        self.engine = SensorQualityEngine(
            load_quality_config()
        )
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
            result = self.sample(height, step=step)

            if result.event:
                events.append(result.event)

        return events

    def test_normal_operation(self):
        self.assertEqual(self.feed(10.5, 100), [])
        self.assertEqual(self.engine.suspect_samples, 0)
        self.assertEqual(self.engine.fault_count, 0)

    def test_isolated_suspect_measurements(self):
        for height in (32, 32.88, 33.98, 33.99, 34):
            result = self.sample(height)

            self.assertEqual(result.quality, "suspect")
            self.assertFalse(result.usable_for_alarm)
            self.assertIsNone(result.event)
            self.assertEqual(self.feed(10.5, 10), [])

        self.assertEqual(self.engine.suspect_samples, 5)
        self.assertEqual(self.engine.fault_count, 0)

    def test_threshold_boundary(self):
        result = self.sample(31.99)
        self.assertTrue(result.usable_for_alarm)

        result = self.sample(32)
        self.assertFalse(result.usable_for_alarm)

    def test_plausible_high_water(self):
        for height in (14, 18, 21, 25, 30):
            result = self.sample(height)
            self.assertTrue(result.usable_for_alarm)

    def test_confirmed_fault(self):
        self.assertEqual(self.feed(33.99, 5), [])

        result = self.sample(33.99)

        self.assertEqual(result.event, "sensor_fault")
        self.assertTrue(result.fault_active)
        self.assertEqual(result.fault_count, 1)
        self.assertEqual(result.suspect_samples, 6)
        self.assertEqual(result.fault_duration_seconds, 5)

    def test_minimum_fault_duration(self):
        self.assertEqual(
            self.feed(33.99, 6, step=0.5), []
        )

        self.assertEqual(
            self.feed(33.99, 5, step=0.5),
            ["sensor_fault"],
        )

    def test_duplicate_samples(self):
        self.sample(33.99)

        for _ in range(30):
            self.now += 1

            result = self.engine.evaluate(
                sample_id=self.sample_id,
                water_height_in=33.99,
                fresh=True,
                now=self.now,
            )

            self.assertFalse(result.new_sample)
            self.assertIsNone(result.event)

        self.assertEqual(self.engine.suspect_samples, 1)
        self.assertEqual(self.engine.fault_count, 0)

    def test_out_of_order_samples(self):
        self.sample(33.99)

        result = self.engine.evaluate(
            sample_id=self.sample_id - 1,
            water_height_in=33.99,
            fresh=True,
            now=self.now + 1,
        )

        self.assertFalse(result.new_sample)
        self.assertEqual(self.engine.suspect_samples, 1)

    def test_gap_interrupts_confirmation(self):
        self.assertEqual(self.feed(33.99, 5), [])
        self.assertIsNone(
            self.sample(33.99, step=4).event
        )
        self.assertEqual(self.feed(33.99, 4), [])
        self.assertEqual(
            self.feed(33.99, 1), ["sensor_fault"]
        )

    def test_stale_interrupts_confirmation(self):
        self.assertEqual(self.feed(33.99, 5), [])

        result = self.sample(33.99, fresh=False)

        self.assertEqual(result.quality, "unavailable")
        self.assertEqual(self.feed(33.99, 5), [])
        self.assertEqual(
            self.feed(33.99, 1), ["sensor_fault"]
        )

    def test_invalid_measurements(self):
        for height in (
            None,
            float("nan"),
            float("inf"),
            "33.99",
            True,
        ):
            result = self.sample(height)
            self.assertEqual(result.quality, "unavailable")
            self.assertFalse(result.usable_for_alarm)
            self.assertIsNone(result.event)

    def test_missing_sample_identifier(self):
        result = self.engine.evaluate(
            sample_id=None,
            water_height_in=33.99,
            fresh=True,
            now=1.0,
        )

        self.assertEqual(result.quality, "unavailable")
        self.assertEqual(self.engine.suspect_samples, 0)

    def test_recovery_confirmation(self):
        self.assertEqual(
            self.feed(33.99, 6), ["sensor_fault"]
        )

        self.assertEqual(self.feed(10.5, 10), [])
        self.assertTrue(self.engine.fault_active)

        result = self.sample(10.5)

        self.assertEqual(result.event, "sensor_recovery")
        self.assertFalse(result.fault_active)
        self.assertEqual(result.fault_duration_seconds, 16)

    def test_recovery_interrupted(self):
        self.feed(33.99, 6)
        self.feed(10.5, 10)
        self.sample(33.99)

        self.assertEqual(self.feed(10.5, 10), [])
        self.assertEqual(
            self.feed(10.5, 1), ["sensor_recovery"]
        )

    def test_stale_data_cannot_clear_fault(self):
        self.feed(33.99, 6)

        for _ in range(30):
            result = self.sample(10.5, fresh=False)
            self.assertTrue(result.fault_active)
            self.assertIsNone(result.event)

    def test_fault_reminders(self):
        self.feed(33.99, 6)

        self.assertEqual(self.feed(33.99, 299), [])
        self.assertEqual(
            self.feed(33.99, 1),
            ["sensor_fault_reminder"],
        )

        self.assertEqual(self.engine.fault_count, 1)

        self.assertEqual(self.feed(33.99, 299), [])
        self.assertEqual(
            self.feed(33.99, 1),
            ["sensor_fault_reminder"],
        )

    def test_second_fault(self):
        self.feed(33.99, 6)
        self.feed(10.5, 11)
        self.feed(33.99, 6)

        self.assertEqual(self.engine.fault_count, 2)
        self.assertEqual(self.engine.suspect_samples, 12)

    def test_monotonic_clock_backward(self):
        self.sample(10.5)

        with self.assertRaises(ValueError):
            self.engine.evaluate(
                sample_id=100,
                water_height_in=33.99,
                fresh=True,
                now=self.now - 1,
            )

    def test_invalid_monotonic_clock(self):
        with self.assertRaises(ValueError):
            self.engine.evaluate(
                sample_id=1,
                water_height_in=33.99,
                fresh=True,
                now=float("nan"),
            )


class IntegrationTests(unittest.TestCase):

    def setUp(self):
        self.quality = SensorQualityEngine(
            load_quality_config()
        )

        self.alarm = AlarmEngine(load_config())
        self.now = 0.0
        self.sample_id = 0

    def sample(self, height, fresh=True):
        self.now += 1
        self.sample_id += 1

        quality = self.quality.evaluate(
            sample_id=self.sample_id,
            water_height_in=height,
            fresh=fresh,
            now=self.now,
        )

        alarm = self.alarm.evaluate(
            sample_id=self.sample_id,
            water_height_in=height,
            fresh=quality.usable_for_alarm,
            now=self.now,
        )

        events = []

        if quality.event:
            events.append(quality.event)

        if alarm:
            events.append(alarm.kind)

        return events

    def feed(self, height, count):
        events = []

        for _ in range(count):
            events.extend(self.sample(height))

        return events

    def test_isolated_spike_generates_no_alarm(self):
        self.feed(10.5, 10)

        self.assertEqual(self.sample(33.99), [])
        self.assertEqual(self.feed(10.5, 10), [])
        self.assertEqual(self.alarm.state, AlarmState.NORMAL)

    def test_sustained_suspect_readings(self):
        self.assertEqual(
            self.feed(33.99, 49),
            ["sensor_fault"],
        )

        self.assertEqual(self.alarm.state, AlarmState.NORMAL)
        self.assertTrue(self.quality.fault_active)

    def test_real_high_water(self):
        self.assertEqual(
            self.feed(14.5, 6),
            ["high_water"],
        )

        self.assertFalse(self.quality.fault_active)

    def test_real_critical_water(self):
        self.assertEqual(
            self.feed(19, 3),
            ["critical_water"],
        )

        self.assertFalse(self.quality.fault_active)

    def test_above_pit_rim_remains_critical(self):
        self.assertEqual(
            self.feed(25, 3),
            ["critical_water"],
        )

    def test_fault_cannot_clear_high_water_alarm(self):
        self.feed(15, 6)

        self.assertEqual(
            self.feed(33.99, 30),
            ["sensor_fault"],
        )

        self.assertEqual(self.alarm.state, AlarmState.HIGH)

    def test_fault_cannot_clear_critical_alarm(self):
        self.feed(19, 3)
        self.feed(33.99, 30)

        self.assertEqual(
            self.alarm.state, AlarmState.CRITICAL
        )

    def test_high_water_during_active_fault(self):
        self.feed(33.99, 6)

        self.assertEqual(
            self.feed(15, 6),
            ["high_water"],
        )

        self.assertTrue(self.quality.fault_active)

    def test_critical_water_during_active_fault(self):
        self.feed(33.99, 6)

        self.assertEqual(
            self.feed(19, 3),
            ["critical_water"],
        )

        self.assertTrue(self.quality.fault_active)

    def test_both_engines_recover(self):
        self.feed(19, 3)
        self.feed(33.99, 6)

        self.assertEqual(self.feed(10.5, 10), [])

        self.assertEqual(
            self.feed(10.5, 1),
            ["sensor_recovery", "recovery"],
        )

        self.assertFalse(self.quality.fault_active)
        self.assertEqual(self.alarm.state, AlarmState.NORMAL)

    def test_sensor_recovery_with_high_water(self):
        self.feed(33.99, 6)

        self.assertEqual(
            self.feed(15, 11),
            ["high_water", "sensor_recovery"],
        )

        self.assertFalse(self.quality.fault_active)
        self.assertEqual(self.alarm.state, AlarmState.HIGH)

    def test_suspect_sample_interrupts_water_confirmation(self):
        self.assertEqual(self.feed(15, 5), [])
        self.assertEqual(self.sample(33.99), [])
        self.assertEqual(self.feed(15, 5), [])
        self.assertEqual(
            self.feed(15, 1), ["high_water"]
        )

    def test_stale_data_preserves_both_fault_states(self):
        self.feed(19, 3)
        self.feed(33.99, 6)

        for _ in range(30):
            self.assertEqual(
                self.sample(10.5, fresh=False), []
            )

        self.assertTrue(self.quality.fault_active)
        self.assertEqual(
            self.alarm.state, AlarmState.CRITICAL
        )


if __name__ == "__main__":
    unittest.main()
