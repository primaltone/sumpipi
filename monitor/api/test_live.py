"""Live API regression tests."""

import os
import time
import unittest

from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from monitor.api.app import create_app


class LiveAPITests(unittest.TestCase):

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        self.root = Path(directory.name)

        self.sump = self.root / "sump_info.txt"
        self.environment = self.root / "temp_humidity.txt"

        self.write_sump()

        self.environment.write_text(
            "2026-12-01 18:30:00 "
            "temperature: 62.78F humidity: 21.3%\n"
        )

        self.app = create_app({
            "TESTING": True,
            "LIVE_DIRECTORY": self.root,
        })

        self.client = self.app.test_client()

    def write_sump(
        self,
        height=10.52,
        cycles=180307,
    ):
        self.sump.write_text(
            f'2026-12-01 18:30:00 '
            f'water height: {height}" '
            f'sump run time: 1180763.82s '
            f'sump cycles: {cycles}\n'
        )

    def get_live(self):
        response = self.client.get("/api/v1/live")
        self.assertEqual(response.status_code, 200)
        return response.json

    def test_healthy_readings(self):
        result = self.get_live()

        self.assertEqual(result["status"], "ok")
        self.assertEqual(
            result["sump"]["data"]["water_height_in"],
            10.52,
        )
        self.assertEqual(
            result["environment"]["data"]["temperature_f"],
            62.78,
        )

    def test_exact_device_counters(self):
        self.write_sump(cycles=(1 << 64) - 1)

        data = self.get_live()["sump"]["data"]

        self.assertEqual(
            data["pump_cycles"],
            "18446744073709551615",
        )
        self.assertEqual(
            data["pump_runtime_seconds"],
            "1180763.82",
        )
        self.assertEqual(data["counter_scope"], "device")

    def test_stale_water(self):
        old = time.time() - 30
        os.utime(self.sump, (old, old))

        result = self.get_live()

        self.assertEqual(result["status"], "degraded")
        self.assertEqual(result["sump"]["status"], "stale")
        self.assertEqual(
            result["sump"]["measurement_quality"],
            "unavailable",
        )

    def test_stale_environment(self):
        old = time.time() - 200
        os.utime(self.environment, (old, old))

        result = self.get_live()

        self.assertEqual(result["status"], "degraded")
        self.assertEqual(
            result["environment"]["status"],
            "stale",
        )

    def test_missing_water(self):
        self.sump.unlink()

        result = self.get_live()

        self.assertEqual(result["status"], "degraded")
        self.assertEqual(result["sump"]["status"], "missing")
        self.assertIsNone(result["sump"]["data"])
        self.assertEqual(
            result["environment"]["status"], "ok"
        )

    def test_missing_both(self):
        self.sump.unlink()
        self.environment.unlink()

        result = self.get_live()

        self.assertEqual(result["status"], "degraded")
        self.assertIsNone(result["sump"]["data"])
        self.assertIsNone(result["environment"]["data"])

    def test_invalid_record(self):
        self.sump.write_text("invalid\n")

        result = self.get_live()

        self.assertEqual(result["sump"]["status"], "invalid")
        self.assertEqual(result["status"], "degraded")

    def test_suspect_water(self):
        for height in (-1, 32, 33.5):
            with self.subTest(height=height):
                self.write_sump(height=height)

                result = self.get_live()

                self.assertEqual(
                    result["sump"]["status"], "ok"
                )
                self.assertEqual(
                    result["sump"]["measurement_quality"],
                    "suspect",
                )
                self.assertEqual(
                    result["status"], "degraded"
                )

    def test_plausible_high_water(self):
        self.write_sump(height=18.5)

        result = self.get_live()

        self.assertEqual(
            result["sump"]["measurement_quality"],
            "valid",
        )

    def test_clock_error(self):
        future = time.time() + 60
        os.utime(self.sump, (future, future))

        result = self.get_live()

        self.assertEqual(
            result["sump"]["status"], "clock_error"
        )
        self.assertEqual(result["status"], "degraded")

    def test_internal_metadata_removed(self):
        result = self.get_live()

        for sensor in ("sump", "environment"):
            self.assertNotIn(
                "sample_identity",
                result[sensor],
            )

    def test_io_error_redaction(self):
        with patch(
            "pathlib.Path.open",
            side_effect=PermissionError(
                "/private/filesystem/path"
            ),
        ):
            response = self.client.get("/api/v1/live")

        self.assertEqual(response.status_code, 200)
        self.assertNotIn(
            b"/private/filesystem/path",
            response.data,
        )
        self.assertEqual(
            response.json["sump"]["status"],
            "io_error",
        )

    def test_no_database_access(self):
        with patch(
            "sqlite3.connect",
            side_effect=AssertionError(
                "Unexpected database access"
            ),
        ):
            self.get_live()


if __name__ == "__main__":
    unittest.main()
