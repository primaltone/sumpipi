"""End-to-end weather acquisition state tests."""

import io
import json
import tempfile
import unittest

from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import Mock, patch

from monitor.weather import forecast
from monitor.weather.health import update_health


class IntegrationTests(unittest.TestCase):

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        self.root = Path(directory.name)
        self.state = self.root / "state.json"
        self.journal = self.root / "journal.jsonl"

        self.sender = Mock(return_value=True)

        self.paths = patch.multiple(
            forecast,
            STATE=self.state,
            JOURNAL=self.journal,
        )
        self.paths.start()
        self.addCleanup(self.paths.stop)

        self.health = patch.object(
            forecast,
            "update_health",
            side_effect=lambda state: update_health(
                state, self.sender
            ),
        )
        self.health.start()
        self.addCleanup(self.health.stop)

    def read_state(self):
        return json.loads(self.state.read_text())

    def read_journal(self):
        return [
            json.loads(line)
            for line in self.journal.read_text().splitlines()
        ]

    def fail(self):
        with patch.object(
            forecast,
            "acquire",
            side_effect=TimeoutError("Simulated NWS outage"),
        ):
            with redirect_stdout(io.StringIO()):
                return forecast.main()

    def succeed(self):
        event = {
            "status": "ok",
            "retrieved_at": forecast.utc_now(),
            "duplicate": True,
        }

        with patch.object(
            forecast,
            "acquire",
            return_value=event,
        ):
            with redirect_stdout(io.StringIO()):
                return forecast.main()

    def test_complete_outage_and_recovery(self):
        for count in range(1, 6):
            self.assertEqual(self.fail(), 1)

            state = self.read_state()

            self.assertEqual(
                state["consecutive_failures"], count
            )

            self.assertEqual(
                self.sender.call_count,
                0 if count < 3 else 1,
            )

        self.assertTrue(
            self.read_state()["outage_reported"]
        )

        self.assertEqual(self.succeed(), 0)
        self.assertEqual(self.sender.call_count, 2)

        state = self.read_state()

        self.assertEqual(
            state["consecutive_failures"], 0
        )
        self.assertFalse(state["outage_reported"])

        events = self.read_journal()

        self.assertEqual(len(events), 6)
        self.assertEqual(
            [event["status"] for event in events],
            ["error"] * 5 + ["ok"],
        )
        self.assertEqual(
            events[-1]["recovered_after_failures"], 5
        )

        self.assertEqual(self.succeed(), 0)
        self.assertEqual(self.sender.call_count, 2)

    def test_brief_outage(self):
        self.assertEqual(self.fail(), 1)
        self.assertEqual(self.fail(), 1)
        self.assertEqual(self.succeed(), 0)

        self.sender.assert_not_called()

        self.assertEqual(
            self.read_state()["consecutive_failures"], 0
        )

    def test_second_independent_outage(self):
        for _ in range(2):
            for _ in range(3):
                self.assertEqual(self.fail(), 1)

            self.assertEqual(self.succeed(), 0)

        self.assertEqual(self.sender.call_count, 4)
        self.assertEqual(len(self.read_journal()), 8)


if __name__ == "__main__":
    unittest.main()
