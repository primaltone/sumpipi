"""Task supervisor completion regression tests."""

import os
import sys
import unittest

from unittest.mock import patch

from monitor.tasks import supervisor, outcome


class SupervisorTests(unittest.TestCase):

    def execute(self, code, partial=None):
        with patch.object(
            supervisor, "send_notification"
        ) as sender:

            result = supervisor.supervise(
                "Test reconstruction",
                [
                    sys.executable,
                    "-c",
                    f"raise SystemExit({code})",
                ],
                notifications=True,
                stall_seconds=30,
                partial_exit_code=partial,
            )

            messages = [
                call.args[0]
                for call in sender.call_args_list
            ]

        return result, messages

    def test_complete(self):
        result, messages = self.execute(0, 2)

        self.assertEqual(result, 0)
        self.assertEqual(len(messages), 2)
        self.assertIn(
            "completed successfully", messages[-1]
        )

    def test_partial(self):
        result, messages = self.execute(2, 2)

        self.assertEqual(result, 2)
        self.assertEqual(len(messages), 2)
        self.assertIn(
            "committed partial results", messages[-1]
        )
        self.assertIn(
            "requires review", messages[-1]
        )

    def test_partial_disabled_by_default(self):
        result, messages = self.execute(2)

        self.assertEqual(result, 2)
        self.assertEqual(len(messages), 1)

    def test_unexpected_failure(self):
        result, messages = self.execute(7, 2)

        self.assertEqual(result, 7)
        self.assertEqual(len(messages), 1)

    def test_cancelled(self):
        result, messages = self.execute(130, 2)

        self.assertEqual(result, 130)
        self.assertEqual(len(messages), 1)

    def test_invalid_partial_codes(self):
        for code in (0, -1, 126, 130, 255):
            with self.subTest(code=code):
                with self.assertRaises(ValueError):
                    supervisor.supervise(
                        "Invalid",
                        [sys.executable, "-c", "pass"],
                        partial_exit_code=code,
                    )


class OutcomeTests(unittest.TestCase):

    def execute(self, result, status):
        with patch.dict(os.environ, {
            "SERVICE_RESULT": result,
            "EXIT_CODE": "exited",
            "EXIT_STATUS": str(status),
        }):
            with patch.object(sys, "argv", [
                "outcome",
                "--name", "Test reconstruction",
                "--notify",
            ]):
                with patch.object(
                    outcome, "send_notification"
                ) as sender:

                    self.assertEqual(outcome.main(), 0)

                    return [
                        call.args[0]
                        for call in sender.call_args_list
                    ]

    def test_complete_no_duplicate(self):
        self.assertEqual(
            self.execute("success", 0), []
        )

    def test_partial_no_duplicate(self):
        self.assertEqual(
            self.execute("success", 2), []
        )

    def test_failure_notification(self):
        messages = self.execute("exit-code", 7)

        self.assertEqual(len(messages), 1)
        self.assertIn("failed", messages[0])

    def test_stopped_notification(self):
        messages = self.execute("exit-code", 130)

        self.assertEqual(len(messages), 1)
        self.assertIn("was stopped", messages[0])


if __name__ == "__main__":
    unittest.main()
