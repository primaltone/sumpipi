"""Regression tests for continuous monitoring."""

import os
import tempfile
import unittest

from pathlib import Path
from unittest.mock import patch

from monitor.app.alarm_engine import AlarmState
from monitor.app.dry_run import DryRunMonitor, SampleTracker
from monitor.app.live_data import read_live_data


def sensor(identity, height=10.5, status="ok"):
    return {
        "sample_identity": identity,
        "status": status,
        "age_seconds": 0.0,
        "max_age_seconds": 10.0,
        "error": None,
        "data": {
            "water_height_in": height,
            "pump_cycles": 180307,
            "pump_runtime_seconds": "1180763.82",
        },
    }


class SampleTrackerTests(unittest.TestCase):

    def setUp(self):
        self.tracker = SampleTracker()

    def test_first_sample(self):
        changed, status = self.tracker.observe(
            sensor((1, 2, 100)), 1.0
        )

        self.assertTrue(changed)
        self.assertEqual(status, "ok")
        self.assertEqual(self.tracker.sequence, 1)

    def test_duplicate_observation(self):
        data = sensor((1, 2, 100))

        self.tracker.observe(data, 1.0)

        for n in range(2, 10):
            changed, status = self.tracker.observe(
                data, float(n)
            )

            self.assertFalse(changed)
            self.assertEqual(status, "ok")

        self.assertEqual(self.tracker.sequence, 1)

    def test_inode_reuse(self):
        self.tracker.observe(
            sensor((1, 2, 100)), 1.0
        )

        changed, status = self.tracker.observe(
            sensor((1, 2, 200)), 2.0
        )

        self.assertTrue(changed)
        self.assertEqual(self.tracker.sequence, 2)

    def test_clock_adjustment(self):
        self.tracker.observe(
            sensor((1, 2, 200)), 1.0
        )

        changed, status = self.tracker.observe(
            sensor((1, 3, 100)), 2.0
        )

        self.assertTrue(changed)
        self.assertEqual(self.tracker.sequence, 2)

    def test_monotonic_staleness(self):
        data = sensor((1, 2, 100))

        self.tracker.observe(data, 1.0)

        changed, status = self.tracker.observe(
            data, 11.0
        )

        self.assertEqual(status, "ok")

        changed, status = self.tracker.observe(
            data, 11.1
        )

        self.assertFalse(changed)
        self.assertEqual(status, "stale_monotonic")

    def test_new_sample_after_staleness(self):
        self.tracker.observe(
            sensor((1, 2, 100)), 1.0
        )

        self.tracker.observe(
            sensor((1, 2, 100)), 12.0
        )

        changed, status = self.tracker.observe(
            sensor((1, 3, 200)), 13.0
        )

        self.assertTrue(changed)
        self.assertEqual(status, "ok")

    def test_missing_file(self):
        changed, status = self.tracker.observe(
            sensor(None, status="missing"), 1.0
        )

        self.assertFalse(changed)
        self.assertEqual(status, "missing")
        self.assertEqual(self.tracker.sequence, 0)

    def test_invalid_file_status_preserved(self):
        changed, status = self.tracker.observe(
            sensor((1, 2, 100), status="invalid"),
            1.0,
        )

        self.assertTrue(changed)
        self.assertEqual(status, "invalid")


class LiveIdentityTests(unittest.TestCase):

    def test_atomic_replacement_identity(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "sump_info.txt"

            record = (
                '2026-11-30 21:00:00 '
                'water height: 10.50" '
                'sump run time: 1180763.82s '
                'sump cycles: 180307\n'
            )

            path.write_text(record)

            first = read_live_data(root)["sump"]

            duplicate = read_live_data(root)["sump"]

            self.assertEqual(
                first["sample_identity"],
                duplicate["sample_identity"],
            )

            temporary = root / "replacement.txt"
            temporary.write_text(record)
            os.replace(temporary, path)

            second = read_live_data(root)["sump"]

            self.assertNotEqual(
                first["sample_identity"],
                second["sample_identity"],
            )

            self.assertEqual(
                first["data"],
                second["data"],
            )


class MonitorTests(unittest.TestCase):

    def setUp(self):
        # Use an exactly representable synthetic clock origin.
        # A real monotonic float can round elapsed boundary times.
        with patch(
            "monitor.app.dry_run.time.monotonic",
            return_value=1000.0,
        ):
            self.monitor = DryRunMonitor(
                Path("/unused"), 300.0
            )

        self.now = self.monitor.started
        self.identity = 0

        self.emitter = patch(
            "monitor.app.dry_run.emit"
        )

        self.emit = self.emitter.start()
        self.addCleanup(self.emitter.stop)

    def observe(
        self,
        height,
        *,
        new=True,
        step=1.0,
        status="ok",
    ):
        self.now += step

        if new:
            self.identity += 1

        data = {
            "sump": sensor(
                (1, 2, self.identity),
                height,
                status,
            ),
            "environment": sensor((1, 3, 1)),
        }

        data["environment"]["max_age_seconds"] = 180

        with patch(
            "monitor.app.dry_run.read_live_data",
            return_value=data,
        ), patch(
            "monitor.app.dry_run.time.monotonic",
            return_value=self.now,
        ):
            self.monitor.observe()

    def feed(self, height, count):
        for _ in range(count):
            self.observe(height)

    def events(self):
        return [
            call.args[0]
            for call in self.emit.call_args_list
        ]

    def test_duplicate_does_not_confirm_alarm(self):
        self.observe(15)

        for _ in range(25):
            self.observe(
                15, new=False, step=0.2
            )

        self.assertEqual(
            self.monitor.alarm.state,
            AlarmState.NORMAL,
        )

        self.assertEqual(
            self.monitor.counts["plausible_samples"],
            1,
        )

    def test_duplicates_do_not_interrupt_confirmation(self):
        for _ in range(6):
            self.observe(15, step=0.25)

            for _ in range(3):
                self.observe(
                    15, new=False, step=0.25
                )

        self.assertEqual(
            self.monitor.alarm.state,
            AlarmState.HIGH,
        )

        self.assertEqual(
            self.events().count("high_water"), 1
        )

    def test_isolated_suspect_sample(self):
        self.feed(10.5, 3)
        self.observe(33.99)
        self.feed(10.5, 10)

        self.assertEqual(
            self.events().count("suspect_measurement"),
            1,
        )

        self.assertNotIn(
            "sensor_fault", self.events()
        )

        self.assertEqual(
            self.monitor.alarm.state,
            AlarmState.NORMAL,
        )

    def test_sustained_sensor_fault(self):
        self.feed(33.99, 6)

        self.assertTrue(
            self.monitor.quality.fault_active
        )

        self.assertEqual(
            self.events().count("sensor_fault"), 1
        )

        self.assertNotIn(
            "critical_water", self.events()
        )

    def test_critical_water(self):
        self.feed(19, 3)

        self.assertEqual(
            self.monitor.alarm.state,
            AlarmState.CRITICAL,
        )

        self.assertIn(
            "critical_water", self.events()
        )

    def test_stale_data_cannot_clear_alarm(self):
        self.feed(19, 3)

        for _ in range(20):
            self.observe(
                10.5, status="stale"
            )

        self.assertEqual(
            self.monitor.alarm.state,
            AlarmState.CRITICAL,
        )

        self.assertNotIn(
            "recovery", self.events()
        )

    def test_sensor_fault_cannot_clear_alarm(self):
        self.feed(19, 3)
        self.feed(33.99, 20)

        self.assertTrue(
            self.monitor.quality.fault_active
        )

        self.assertEqual(
            self.monitor.alarm.state,
            AlarmState.CRITICAL,
        )

    def test_combined_recovery(self):
        self.feed(19, 3)
        self.feed(33.99, 6)
        self.feed(10.5, 11)

        self.assertFalse(
            self.monitor.quality.fault_active
        )

        self.assertEqual(
            self.monitor.alarm.state,
            AlarmState.NORMAL,
        )

        self.assertIn(
            "sensor_recovery", self.events()
        )

        self.assertIn(
            "recovery", self.events()
        )

    def test_summary_excludes_suspect_values(self):
        self.observe(10.2)
        self.observe(10.8)
        self.observe(33.99)

        self.monitor.summary(self.now)

        summary = self.emit.call_args.kwargs

        self.assertEqual(
            summary["minimum_plausible_water_in"],
            10.2,
        )

        self.assertEqual(
            summary["maximum_plausible_water_in"],
            10.8,
        )

        self.assertEqual(
            summary["counts"]["suspect_samples"], 1
        )

        self.assertEqual(
            summary["counts"]["plausible_samples"], 2
        )

        self.assertEqual(
            len(self.monitor.counts), 0
        )

    def test_availability_transitions(self):
        self.observe(10.5)

        self.observe(
            10.5, new=False, status="stale"
        )

        self.observe(
            10.5, new=False, status="stale"
        )

        self.observe(10.5)

        statuses = [
            call.kwargs["status"]
            for call in self.emit.call_args_list
            if call.args[0] == "sensor_status_change"
            and call.kwargs["sensor"] == "sump"
        ]

        self.assertEqual(
            statuses, ["ok", "stale", "ok"]
        )


if __name__ == "__main__":
    unittest.main()
