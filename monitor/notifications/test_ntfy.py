"""Notification configuration and delivery tests."""

from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch, MagicMock
from urllib.error import HTTPError, URLError

import unittest

from monitor.notifications import ntfy


class NotificationTests(unittest.TestCase):

    def setUp(self):

        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.root = Path(self.temp.name)

        self.topic = "sumppi-dev-test-secret"

        self.path = (
            self.root / "ntfy-development-topic"
        )

        self.path.write_text(self.topic + "\n")
        self.path.chmod(0o600)

        config = patch.object(
            ntfy, "CONFIG_DIR", self.root
        )

        config.start()
        self.addCleanup(config.stop)

        network = patch.object(ntfy, "urlopen")
        self.network = network.start()
        self.addCleanup(network.stop)

        sleep = patch.object(ntfy.time, "sleep")
        self.sleep = sleep.start()
        self.addCleanup(sleep.stop)

        self.response = MagicMock()
        self.response.__enter__.return_value.status = 200

        self.network.return_value = self.response

    def http_error(self, code):

        return HTTPError(
            f"https://ntfy.sh/{self.topic}",
            code,
            "Simulated error",
            {},
            None
        )

    def test_load_topic(self):

        self.assertEqual(
            ntfy.load_topic(),
            self.topic
        )

    def test_missing_configuration(self):

        self.path.unlink()

        with self.assertRaises(ntfy.NotificationError):
            ntfy.load_topic()

    def test_insecure_permissions(self):

        self.path.chmod(0o644)

        with self.assertRaises(ntfy.NotificationError):
            ntfy.load_topic()

    def test_invalid_topic(self):

        self.path.write_text("invalid/topic\n")

        with self.assertRaises(ntfy.NotificationError):
            ntfy.load_topic()

    def test_invalid_channel(self):

        with self.assertRaises(ntfy.NotificationError):
            ntfy.load_topic("../invalid")

    def test_operations_separate(self):

        with self.assertRaises(ntfy.NotificationError):
            ntfy.load_topic("operations")

    def test_success(self):

        self.assertTrue(ntfy.notify("Test message"))

        self.network.assert_called_once()
        self.sleep.assert_not_called()

    def test_request_contents(self):

        ntfy.notify(
            "Test message",
            title="SumpPi Development",
            priority="high",
            tags=("warning", "computer"),
            timeout=7
        )

        args, kwargs = self.network.call_args
        request = args[0]

        self.assertEqual(request.get_method(), "POST")
        self.assertEqual(request.data, b"Test message")

        self.assertEqual(
            request.full_url,
            f"https://ntfy.sh/{self.topic}"
        )

        self.assertEqual(
            request.get_header("Title"),
            "SumpPi Development"
        )

        self.assertEqual(
            request.get_header("Priority"),
            "high"
        )

        self.assertEqual(
            request.get_header("Tags"),
            "warning,computer"
        )

        self.assertEqual(kwargs["timeout"], 7)

    def test_network_retry(self):

        self.network.side_effect = [
            URLError("Temporary network failure"),
            self.response
        ]

        self.assertTrue(ntfy.notify("Test"))

        self.assertEqual(self.network.call_count, 2)
        self.sleep.assert_called_once_with(2)

    def test_timeout_retry(self):

        self.network.side_effect = [
            TimeoutError(),
            TimeoutError(),
            self.response
        ]

        self.assertTrue(ntfy.notify("Test"))

        self.assertEqual(self.network.call_count, 3)
        self.assertEqual(self.sleep.call_count, 2)

    def test_server_error_retry(self):

        self.network.side_effect = [
            self.http_error(503),
            self.response
        ]

        self.assertTrue(ntfy.notify("Test"))

        self.assertEqual(self.network.call_count, 2)

    def test_rate_limit_retry(self):

        self.network.side_effect = [
            self.http_error(429),
            self.response
        ]

        self.assertTrue(ntfy.notify("Test"))

        self.assertEqual(self.network.call_count, 2)

    def test_permanent_http_error(self):

        self.network.side_effect = self.http_error(403)

        with self.assertRaises(ntfy.NotificationError):
            ntfy.notify("Test")

        self.network.assert_called_once()
        self.sleep.assert_not_called()

    def test_retry_exhaustion(self):

        self.network.side_effect = URLError(
            f"Failure involving {self.topic}"
        )

        with self.assertRaises(
            ntfy.NotificationError
        ) as result:

            ntfy.notify("Test")

        self.assertEqual(self.network.call_count, 3)
        self.assertEqual(self.sleep.call_count, 2)

        self.assertNotIn(
            self.topic,
            str(result.exception)
        )

    def test_http_error_redaction(self):

        self.network.side_effect = self.http_error(403)

        with self.assertRaises(
            ntfy.NotificationError
        ) as result:

            ntfy.notify("Test")

        self.assertNotIn(
            self.topic,
            str(result.exception)
        )

    def test_invalid_priority(self):

        with self.assertRaises(ntfy.NotificationError):
            ntfy.notify("Test", priority="invalid")

        self.network.assert_not_called()

    def test_invalid_attempts(self):

        for value in (0, 6, 1.5):

            with self.subTest(value=value):

                with self.assertRaises(
                    ntfy.NotificationError
                ):
                    ntfy.notify("Test", attempts=value)

        self.network.assert_not_called()

    def test_invalid_timing(self):

        for options in (
            {"timeout": 0},
            {"timeout": 61},
            {"retry_delay": -1},
            {"retry_delay": 61}
        ):

            with self.subTest(options=options):

                with self.assertRaises(
                    ntfy.NotificationError
                ):
                    ntfy.notify("Test", **options)

        self.network.assert_not_called()

    def test_empty_message(self):

        with self.assertRaises(ntfy.NotificationError):
            ntfy.notify("   ")

        self.network.assert_not_called()

    def test_oversized_message(self):

        with self.assertRaises(ntfy.NotificationError):
            ntfy.notify("x" * 4097)

        self.network.assert_not_called()

    def test_invalid_title(self):

        for title in ("", "Test\nHeader", "x" * 201):

            with self.subTest(title=title):

                with self.assertRaises(
                    ntfy.NotificationError
                ):
                    ntfy.notify("Test", title=title)

        self.network.assert_not_called()

    def test_invalid_tags(self):

        with self.assertRaises(ntfy.NotificationError):
            ntfy.notify("Test", tags=("bad,tag",))

        self.network.assert_not_called()


if __name__ == "__main__":
    unittest.main()
