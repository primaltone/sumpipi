"""Tests for weather acquisition notification policy."""

import unittest
from unittest.mock import Mock

from monitor.weather.health import update_health
from monitor.notifications.ntfy import NotificationError


class HealthTests(unittest.TestCase):

    def setUp(self):
        self.sender = Mock(return_value=True)

    def test_normal_success(self):
        state = {"consecutive_failures": 0}
        self.assertEqual(
            update_health(state, self.sender),
            "not_required"
        )
        self.sender.assert_not_called()

    def test_first_two_failures(self):
        for count in (1, 2):
            state = {"consecutive_failures": count}
            self.assertEqual(
                update_health(state, self.sender),
                "not_required"
            )
        self.sender.assert_not_called()

    def test_third_failure(self):
        state = {"consecutive_failures": 3}
        self.assertEqual(
            update_health(state, self.sender),
            "accepted"
        )
        self.assertTrue(state["outage_reported"])
        self.sender.assert_called_once()

    def test_no_duplicate_outage_notification(self):
        state = {
            "consecutive_failures": 4,
            "outage_reported": True
        }
        self.assertEqual(
            update_health(state, self.sender),
            "not_required"
        )
        self.sender.assert_not_called()

    def test_failed_notification_retries(self):
        state = {"consecutive_failures": 3}
        self.sender.side_effect = NotificationError("Test")

        self.assertEqual(
            update_health(state, self.sender),
            "delivery_failed"
        )
        self.assertFalse(state.get("outage_reported", False))

        self.sender.side_effect = None
        state["consecutive_failures"] = 4

        self.assertEqual(
            update_health(state, self.sender),
            "accepted"
        )
        self.assertTrue(state["outage_reported"])

    def test_recovery(self):
        state = {
            "consecutive_failures": 0,
            "outage_reported": True
        }
        self.assertEqual(
            update_health(state, self.sender),
            "accepted"
        )
        self.assertFalse(state["outage_reported"])
        self.sender.assert_called_once()

    def test_failed_recovery_notification(self):
        state = {
            "consecutive_failures": 0,
            "outage_reported": True
        }
        self.sender.side_effect = NotificationError("Test")

        self.assertEqual(
            update_health(state, self.sender),
            "delivery_failed"
        )
        self.assertTrue(state["outage_reported"])

        self.sender.side_effect = None

        self.assertEqual(
            update_health(state, self.sender),
            "accepted"
        )
        self.assertFalse(state["outage_reported"])

    def test_unreported_outage_recovers_silently(self):
        state = {
            "consecutive_failures": 0,
            "outage_reported": False
        }
        self.assertEqual(
            update_health(state, self.sender),
            "not_required"
        )
        self.sender.assert_not_called()


if __name__ == "__main__":
    unittest.main()
