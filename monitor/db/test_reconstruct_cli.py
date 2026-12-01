"""Reconstruction CLI regression tests."""

import unittest

from contextlib import redirect_stdout
from io import StringIO
from unittest.mock import patch

from monitor.db import reconstruct_cli as cli
from monitor.notifications.ntfy import NotificationError


class ProgressReporterTests(unittest.TestCase):

    def setUp(self):
        self.event = {
            "phase": "scanning",
            "observations": 50000,
            "expected_observations": 100000,
            "percent": 50.0,
            "observations_per_second": 10000,
            "elapsed_seconds": 3600,
            "eta_seconds": 3600,
            "accepted_cycles": 100,
            "accepted_runtime_ms": 700000,
            "provisional_cycles": 0,
            "provisional_runtime_ms": 0,
            "activity_records": 100,
            "discontinuities": 0,
            "segments": 1,
        }

        output = redirect_stdout(StringIO())
        output.__enter__()
        self.addCleanup(output.__exit__, None, None, None)

    @patch.object(cli, "notify")
    def test_notifications_disabled(self, sender):
        reporter = cli.ProgressReporter(0)
        reporter(self.event)
        sender.assert_not_called()

    @patch.object(cli, "notify")
    def test_hourly_notification(self, sender):
        with patch.object(
            cli, "monotonic", return_value=0
        ):
            reporter = cli.ProgressReporter(1)

        with patch.object(
            cli, "monotonic", return_value=3599
        ):
            reporter(self.event)

        sender.assert_not_called()

        with patch.object(
            cli, "monotonic", return_value=3600
        ):
            reporter(self.event)
            reporter(self.event)

        sender.assert_called_once()

        with patch.object(
            cli, "monotonic", return_value=7200
        ):
            reporter(self.event)

        self.assertEqual(sender.call_count, 2)

    @patch.object(cli, "notify")
    def test_committing_notification_suppressed(self, sender):
        reporter = cli.ProgressReporter(1)
        reporter.last_notification -= 7200

        self.event["phase"] = "committing"

        reporter(self.event)
        sender.assert_not_called()

    @patch.object(cli, "notify")
    def test_notification_failure_nonfatal(self, sender):
        sender.side_effect = NotificationError("test")

        reporter = cli.ProgressReporter(1)
        reporter.last_notification -= 7200

        reporter(self.event)
        sender.assert_called_once()

    def test_duration_format(self):
        self.assertEqual(cli.duration(None), "unknown")
        self.assertEqual(cli.duration(0), "00:00:00")
        self.assertEqual(cli.duration(3661), "01:01:01")

    def test_signal_handler(self):
        import signal

        with self.assertRaisesRegex(
            KeyboardInterrupt, "SIGTERM"
        ):
            cli.cancel(signal.SIGTERM, None)


if __name__ == "__main__":
    unittest.main()
