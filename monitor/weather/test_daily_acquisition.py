"""Daily acquisition and health regression tests."""

import csv
import fcntl
import io
import json
import tempfile
import unittest

from datetime import date
from pathlib import Path
from unittest.mock import Mock, patch

from monitor.weather import daily
from monitor.weather.daily_health import update_health
from monitor.notifications.ntfy import NotificationError


class DailyAcquisitionTests(unittest.TestCase):

    def setUp(self):
        self.start = date(2026, 11, 1)
        self.end = date(2026, 11, 30)

    def row(self, day="2026-11-22"):
        result = {
            "STATION": daily.STATION,
            "DATE": day,
            "PRCP": "0.50",
            "TMIN": "39",
            "TMAX": "70",
            "SNOW": "0.0",
            "SNWD": "0.0",
        }

        for field in ("PRCP", "TMIN", "TMAX",
                      "SNOW", "SNWD"):
            result[field + "_ATTRIBUTES"] = ",,"

        return result

    def csv_bytes(self, *rows):
        stream = io.StringIO()

        writer = csv.DictWriter(
            stream,
            fieldnames=list(self.row()),
        )

        writer.writeheader()
        writer.writerows(rows)

        return stream.getvalue().encode()

    def validate(self, raw):
        return daily.validate(
            raw, self.start, self.end
        )

    def test_request_window(self):
        self.assertEqual(
            daily.request_window(date(2026, 12, 1)),
            (self.start, self.end),
        )

    def test_valid_response(self):
        result = self.validate(
            self.csv_bytes(self.row())
        )

        self.assertEqual(result["records"], 1)
        self.assertEqual(
            result["unpublished_completed_days"], 8
        )
        self.assertEqual(
            len(result["missing_dates"]), 29
        )

    def test_wrong_station(self):
        row = self.row()
        row["STATION"] = "WRONG"

        with self.assertRaises(ValueError):
            self.validate(self.csv_bytes(row))

    def test_outside_window(self):
        with self.assertRaises(ValueError):
            self.validate(
                self.csv_bytes(self.row("2026-12-01"))
            )

    def test_duplicate_date(self):
        with self.assertRaises(ValueError):
            self.validate(
                self.csv_bytes(self.row(), self.row())
            )

    def test_empty_response(self):
        with self.assertRaises(ValueError):
            self.validate(self.csv_bytes())

    def test_invalid_columns(self):
        with self.assertRaises(ValueError):
            self.validate(b"STATION,DATE\\n")

    def test_oversized_response(self):
        with self.assertRaises(ValueError):
            self.validate(
                b"x" * (daily.MAX_BYTES + 1)
            )

    def test_missing_precipitation(self):
        row = self.row()
        row["PRCP"] = ""

        result = self.validate(self.csv_bytes(row))
        self.assertEqual(result["records"], 1)

    def test_atomic_archive(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)

            with patch.object(
                daily.import_daily, "ROOT", root
            ):
                raw = self.csv_bytes(self.row())

                first, digest, duplicate = daily.archive(
                    raw, date(2026, 12, 1)
                )

                self.assertFalse(duplicate)
                self.assertEqual(first.read_bytes(), raw)

                second, digest2, duplicate = daily.archive(
                    raw, date(2026, 12, 1)
                )

                self.assertTrue(duplicate)
                self.assertEqual(first, second)
                self.assertEqual(digest, digest2)

                first.write_bytes(b"corrupt")

                with self.assertRaises(ValueError):
                    daily.archive(raw, date(2026, 12, 1))


class DailyHealthTests(unittest.TestCase):

    def test_notification_threshold(self):
        sender = Mock()

        state = {
            "consecutive_failures": 2,
            "outage_reported": False,
        }

        self.assertEqual(
            update_health(state, sender),
            "not_required",
        )

        sender.assert_not_called()

        state["consecutive_failures"] = 3

        self.assertEqual(
            update_health(state, sender), "accepted"
        )

        self.assertTrue(state["outage_reported"])
        sender.assert_called_once()

    def test_outage_suppression(self):
        sender = Mock()

        state = {
            "consecutive_failures": 5,
            "outage_reported": True,
        }

        self.assertEqual(
            update_health(state, sender),
            "not_required",
        )

        sender.assert_not_called()

    def test_recovery(self):
        sender = Mock()

        state = {
            "consecutive_failures": 0,
            "outage_reported": True,
        }

        self.assertEqual(
            update_health(state, sender), "accepted"
        )

        self.assertFalse(state["outage_reported"])
        sender.assert_called_once()

    def test_delivery_failure(self):
        sender = Mock(
            side_effect=NotificationError("test")
        )

        state = {
            "consecutive_failures": 3,
            "outage_reported": False,
        }

        self.assertEqual(
            update_health(state, sender),
            "delivery_failed",
        )

        self.assertFalse(state["outage_reported"])


class DailyIntegrationTests(unittest.TestCase):

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)

        self.root = Path(temp.name)

        for name, filename in (
            ("STATE", "state.json"),
            ("LOCK", "daily.lock"),
            ("JOURNAL", "journal.jsonl"),
        ):
            patcher = patch.object(
                daily, name, self.root / filename
            )
            patcher.start()
            self.addCleanup(patcher.stop)

    def test_concurrent_execution(self):
        with daily.LOCK.open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)

            with patch.object(
                daily, "acquire"
            ) as acquire:
                self.assertEqual(daily.main(), 75)
                acquire.assert_not_called()

    def test_outage_and_recovery(self):
        sender = Mock()

        with patch.object(
            daily,
            "update_health",
            side_effect=lambda state:
                update_health(state, sender),
        ):
            with patch.object(
                daily,
                "acquire",
                side_effect=TimeoutError("test"),
            ):
                for _ in range(5):
                    self.assertEqual(daily.main(), 1)

            self.assertEqual(sender.call_count, 1)

            with patch.object(
                daily,
                "acquire",
                return_value={"status": "ok"},
            ):
                self.assertEqual(daily.main(), 0)

            self.assertEqual(sender.call_count, 2)

        state = daily.load_state()

        self.assertEqual(
            state["consecutive_failures"], 0
        )

        self.assertFalse(state["outage_reported"])

        events = [
            json.loads(line)
            for line in daily.JOURNAL.read_text().splitlines()
        ]

        self.assertEqual(len(events), 6)

        self.assertEqual(
            events[-1]["recovered_after_failures"], 5
        )


if __name__ == "__main__":
    unittest.main()
