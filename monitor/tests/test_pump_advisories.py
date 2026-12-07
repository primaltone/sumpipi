import tempfile
import unittest
from pathlib import Path

from monitor.app import alarm_settings
from monitor.app.production_alarm import Monitor
from monitor.app.pump_advisories import PumpAdvisories, Sample


def detector():
    return PumpAdvisories(cycle_limit=30, runtime_limit=240, attempts=2, drawdown=0.75)


def samples(period, reading, runtime=7, duration=1000):
    for now in range(0, duration, 4):
        count = now // period
        yield Sample(now, reading(now), count, count * runtime)


class PumpAdvisoryTests(unittest.TestCase):
    def test_unusual_pump_use_requires_coverage(self):
        for period, runtime, expected in ((40, 7, False), (28, 7, True), (90, 28, True)):
            with self.subTest(period=period, runtime=runtime):
                advisories = detector()
                for sample in samples(period, lambda _: 10.6, runtime):
                    advisories.observe(sample)
                    if sample.seconds < 900:
                        self.assertIsNone(advisories.unusual)
                self.assertIs(advisories.unusual, expected)
                advisories.observe(Sample(1015, 10.5, 0, 0))
                self.assertIsNone(advisories.unusual)

    def test_rising_floor_and_uncounted_drawdown(self):
        advisories = detector()
        for sample in samples(60, lambda t: 12 + min(t // 60, 2) * 0.6, duration=152):
            advisories.observe(sample)
        self.assertTrue(advisories.ineffective)
        for now in range(152, 177, 4):
            advisories.observe(Sample(now, 8.0, 2, 14))
        self.assertFalse(advisories.ineffective)

    def test_successful_drawdowns_do_not_trigger(self):
        advisories = detector()
        for sample in samples(60, lambda t: 12 if 8 < t % 60 < 56 else 8, duration=400):
            self.assertIsNot(advisories.observe(sample).get("ineffective"), True)

    def test_monitor_queues_each_active_episode_once(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "alarms.db"
            monitor = Monitor(path)
            self.addCleanup(monitor.db.close)
            for sample in samples(28, lambda _: 10.6):
                data = {"water_height_in": sample.inches, "pump_cycles": sample.cycles,
                        "pump_runtime_seconds": str(sample.runtime)}
                events = monitor.evaluate_pump(data, sample.seconds, True)
                if events:
                    monitor.save(events)
            self.assertTrue(monitor.snapshot()["pump_unusual"])
            self.assertEqual(monitor.db.execute("""
                SELECT COUNT(*) FROM alarm_events WHERE event='pump_unusual'
            """).fetchone()[0], 1)
            resumed = Monitor(path)
            self.addCleanup(resumed.db.close)
            self.assertTrue(resumed.snapshot()["pump_unusual"])
            self.assertEqual(resumed.evaluate_pump({}, 2000, False), [])
            self.assertTrue(resumed.snapshot()["pump_unusual"])

    def test_legacy_alarm_settings_default_to_enabled(self):
        with tempfile.TemporaryDirectory() as directory:
            monitor = Monitor(Path(directory) / "alarms.db")
            self.addCleanup(monitor.db.close)
            legacy = {key: value for key, value in alarm_settings.defaults().items()
                      if not key.startswith("pump_")}
            with monitor.db:
                alarm_settings.write(monitor.db, legacy, "2026-12-06T22:00:00-05:00")
            _, result = alarm_settings.read(monitor.db)
            self.assertTrue(result["pump_ineffective_enabled"])
            self.assertTrue(result["pump_unusual_enabled"])
            self.assertEqual(result["pump_unusual_cycles"], 30)
            self.assertEqual(result["pump_unusual_runtime_seconds"], 240)
