import os
import tempfile
import time
import unittest
from pathlib import Path

from monitor.app.live_data import (
    parse_sump_record,
    parse_environment_record,
    read_sensor,
    read_live_data,
    WATER_MAX_AGE,
    ENVIRONMENT_MAX_AGE,
)

SUMP = (
    '2026-11-30 20:37:40 water height: 10.46" '
    'sump run time: 1180763.82s sump cycles: 180307\n'
)

ENV = (
    '2026-11-30 20:37:19 temperature: 64.58F '
    'humidity: 19.70%\n'
)


class SumpParserTests(unittest.TestCase):

    def test_valid_record(self):
        data = parse_sump_record(SUMP)
        self.assertEqual(data["water_height_in"], 10.46)
        self.assertEqual(data["pump_cycles"], 180307)
        self.assertEqual(
            data["pump_runtime_seconds"], "1180763.82"
        )

    def test_timestamp(self):
        self.assertEqual(
            parse_sump_record(SUMP)["timestamp"],
            "2026-11-30T20:37:40"
        )

    def test_large_cycle_count(self):
        data = parse_sump_record(
            SUMP.replace("180307", "18446744073709551615")
        )
        self.assertEqual(data["pump_cycles"], 2**64 - 1)

    def test_runtime_precision(self):
        data = parse_sump_record(
            SUMP.replace(
                "1180763.82", "18446744073709551.62"
            )
        )
        self.assertEqual(
            data["pump_runtime_seconds"],
            "18446744073709551.62"
        )

    def test_zero_counters(self):
        data = parse_sump_record(
            SUMP.replace("180307", "0")
                .replace("1180763.82", "0.00")
        )
        self.assertEqual(data["pump_cycles"], 0)
        self.assertEqual(data["pump_runtime_seconds"], "0.00")

    def test_negative_water_height(self):
        data = parse_sump_record(
            SUMP.replace("10.46", "-0.25")
        )
        self.assertEqual(data["water_height_in"], -0.25)

    def test_invalid_records(self):
        records = [
            "",
            "invalid",
            SUMP.replace("180307", "-1"),
            SUMP.replace("180307", "18446744073709551616"),
            SUMP.replace("1180763.82", "-1.00"),
            SUMP.replace("1180763.82", "18446744073709551.63"),
            SUMP.replace("10.46", "nan"),
            SUMP.replace("10.46", "inf"),
            SUMP.replace("2026-11-30", "2026-02-30"),
            SUMP.replace("180307", ""),
            SUMP + SUMP,
        ]
        for record in records:
            with self.subTest(record=record):
                with self.assertRaises(ValueError):
                    parse_sump_record(record)


class EnvironmentParserTests(unittest.TestCase):

    def test_valid_record(self):
        data = parse_environment_record(ENV)
        self.assertEqual(data["temperature_f"], 64.58)
        self.assertEqual(data["humidity_percent"], 19.70)

    def test_negative_temperature(self):
        data = parse_environment_record(
            ENV.replace("64.58", "-10.00")
        )
        self.assertEqual(data["temperature_f"], -10.0)

    def test_humidity_boundaries(self):
        for humidity in ("0.00", "100.00"):
            with self.subTest(humidity=humidity):
                data = parse_environment_record(
                    ENV.replace("19.70", humidity)
                )
                self.assertEqual(
                    data["humidity_percent"], float(humidity)
                )

    def test_invalid_records(self):
        records = [
            "",
            "invalid",
            ENV.replace("19.70", "100.01"),
            ENV.replace("19.70", "-0.01"),
            ENV.replace("64.58", "nan"),
            ENV.replace("64.58", "inf"),
            ENV.replace("2026-11-30", "2026-13-30"),
            ENV + ENV,
        ]
        for record in records:
            with self.subTest(record=record):
                with self.assertRaises(ValueError):
                    parse_environment_record(record)


class LiveFileTests(unittest.TestCase):

    def setUp(self):
        self.tempdir = tempfile.TemporaryDirectory()
        self.addCleanup(self.tempdir.cleanup)

        self.root = Path(self.tempdir.name)
        self.sump = self.root / "sump_info.txt"
        self.env = self.root / "temp_humidity.txt"
        self.now = time.time()

        self.write(self.sump, SUMP)
        self.write(self.env, ENV)

    def write(self, path, record, age=0):
        path.write_text(record)
        stamp = self.now - age
        os.utime(path, (stamp, stamp))

    def read_sump(self):
        return read_sensor(
            self.sump,
            parse_sump_record,
            WATER_MAX_AGE,
            now=self.now,
        )

    def read_env(self):
        return read_sensor(
            self.env,
            parse_environment_record,
            ENVIRONMENT_MAX_AGE,
            now=self.now,
        )

    def test_fresh_water(self):
        self.assertEqual(self.read_sump()["status"], "ok")

    def test_water_freshness_boundary(self):
        self.write(self.sump, SUMP, age=9.99)
        self.assertEqual(self.read_sump()["status"], "ok")

        self.write(self.sump, SUMP, age=10.01)
        self.assertEqual(self.read_sump()["status"], "stale")

    def test_environment_normal_interval(self):
        self.write(self.env, ENV, age=61)
        self.assertEqual(self.read_env()["status"], "ok")

    def test_environment_freshness_boundary(self):
        self.write(self.env, ENV, age=179.99)
        self.assertEqual(self.read_env()["status"], "ok")

        self.write(self.env, ENV, age=180.01)
        self.assertEqual(self.read_env()["status"], "stale")

    def test_stale_values_preserved(self):
        self.write(self.sump, SUMP, age=60)
        result = self.read_sump()
        self.assertEqual(result["status"], "stale")
        self.assertEqual(result["data"]["pump_cycles"], 180307)

    def test_missing_file(self):
        self.sump.unlink()
        result = self.read_sump()
        self.assertEqual(result["status"], "missing")
        self.assertIsNone(result["data"])

    def test_invalid_file(self):
        self.write(self.sump, "invalid")
        result = self.read_sump()
        self.assertEqual(result["status"], "invalid")
        self.assertIsNone(result["data"])

    def test_empty_file(self):
        self.write(self.sump, "")
        self.assertEqual(self.read_sump()["status"], "invalid")

    def test_oversized_file(self):
        self.write(self.sump, "x" * 2048)
        self.assertEqual(self.read_sump()["status"], "invalid")

    def test_invalid_encoding(self):
        self.sump.write_bytes(b"\xff\xfe\xff")
        self.assertEqual(self.read_sump()["status"], "invalid")

    def test_io_error(self):
        self.sump.unlink()
        self.sump.mkdir()
        self.assertEqual(self.read_sump()["status"], "io_error")

    def test_future_timestamp(self):
        self.write(self.sump, SUMP, age=-10)
        self.assertEqual(
            self.read_sump()["status"], "clock_error"
        )

    def test_small_clock_difference(self):
        self.write(self.sump, SUMP, age=-1)
        self.assertEqual(self.read_sump()["status"], "ok")

    def test_combined_healthy_status(self):
        result = read_live_data(self.root)
        self.assertEqual(result["schema_version"], 1)
        self.assertEqual(result["status"], "ok")

    def test_combined_degraded_status(self):
        self.env.unlink()
        result = read_live_data(self.root)
        self.assertEqual(result["status"], "degraded")
        self.assertEqual(result["sump"]["status"], "ok")
        self.assertEqual(
            result["environment"]["status"], "missing"
        )

    def test_configured_thresholds(self):
        self.assertEqual(WATER_MAX_AGE, 10.0)
        self.assertEqual(ENVIRONMENT_MAX_AGE, 180.0)


if __name__ == "__main__":
    unittest.main()
