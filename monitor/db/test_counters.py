import unittest

from monitor.db.counters import (
    UINT64_MAX,
    CounterSample,
    CounterTransition,
    TransitionConfig,
    TransitionKind,
    classify_transition
)

from monitor.db.parser import parse_water


class CounterTests(unittest.TestCase):

    def sample(self, cycles, runtime, timestamp=100):
        return CounterSample(
            cycles,
            runtime,
            timestamp
        )

    def transition(
        self,
        dc,
        dr,
        elapsed=5,
        **kwargs
    ):
        return classify_transition(
            self.sample(100, 700000),
            self.sample(
                100 + dc,
                700000 + dr,
                100 + elapsed
            ),
            **kwargs
        )

    def test_baseline(self):
        result = classify_transition(
            None,
            self.sample(100, 700000)
        )

        self.assertEqual(
            result.kind,
            TransitionKind.BASELINE
        )

        self.assertIsNone(result.delta_cycles)
        self.assertIsNone(result.delta_runtime_ms)

    def test_unchanged(self):
        result = self.transition(0, 0)

        self.assertEqual(
            result.kind,
            TransitionKind.UNCHANGED
        )

    def test_single_cycle(self):
        result = self.transition(1, 6840)

        self.assertEqual(
            result.kind,
            TransitionKind.SINGLE_CYCLE
        )

        self.assertEqual(result.delta_cycles, 1)
        self.assertEqual(result.delta_runtime_ms, 6840)

    def test_multiple_cycles(self):
        result = self.transition(2, 16970220)

        self.assertEqual(
            result.kind,
            TransitionKind.MULTIPLE_CYCLES
        )

        self.assertNotIn(
            "long_cycle_candidate",
            result.flags
        )

    def test_both_decrease(self):
        result = self.transition(-10, -70000)

        self.assertEqual(
            result.kind,
            TransitionKind.DISCONTINUITY
        )

    def test_reset_to_zero(self):
        result = self.transition(-100, -700000)

        self.assertEqual(
            result.kind,
            TransitionKind.DISCONTINUITY
        )

        self.assertIn("reset_to_zero", result.flags)

    def test_inconsistent_transitions(self):
        for dc, dr in (
            (0, 1000),
            (1, 0),
            (-1, 0),
            (0, -1000),
            (-1, 1000),
            (1, -1000)
        ):
            with self.subTest(dc=dc, dr=dr):
                result = self.transition(dc, dr)

                self.assertEqual(
                    result.kind,
                    TransitionKind.INCONSISTENT
                )

    def test_gap_boundary(self):
        self.assertNotIn(
            "monitoring_gap",
            self.transition(0, 0, 10).flags
        )

        self.assertIn(
            "monitoring_gap",
            self.transition(0, 0, 11).flags
        )

    def test_duplicate_timestamp(self):
        result = self.transition(1, 7000, 0)

        self.assertIn(
            "duplicate_timestamp",
            result.flags
        )

        self.assertEqual(
            result.kind,
            TransitionKind.SINGLE_CYCLE
        )

    def test_out_of_order(self):
        result = self.transition(0, 0, -10)

        self.assertIn("out_of_order", result.flags)
        self.assertEqual(result.elapsed_seconds, -10)

    def test_unresolved_timestamp(self):
        result = classify_transition(
            self.sample(100, 700000, None),
            self.sample(101, 707000)
        )

        self.assertIn("unresolved_time", result.flags)
        self.assertIsNone(result.elapsed_seconds)

    def test_source_gap(self):
        result = self.transition(
            1, 7000, source_gap=True
        )

        self.assertIn("source_gap", result.flags)

    def test_long_cycle_boundary(self):
        self.assertNotIn(
            "long_cycle_candidate",
            self.transition(1, 59999).flags
        )

        self.assertIn(
            "long_cycle_candidate",
            self.transition(1, 60000).flags
        )

    def test_runtime_exceeds_observation_interval(self):
        result = self.transition(1, 5624160, 2)

        self.assertEqual(
            result.kind,
            TransitionKind.SINGLE_CYCLE
        )

        self.assertIn(
            "long_cycle_candidate",
            result.flags
        )

    def test_configurable_thresholds(self):
        result = self.transition(
            1,
            30000,
            6,
            config=TransitionConfig(
                gap_seconds=5,
                long_cycle_ms=30000
            )
        )

        self.assertIn("monitoring_gap", result.flags)
        self.assertIn("long_cycle_candidate", result.flags)

    def test_invalid_thresholds(self):
        for value in (0, -1, 1.5, True):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    TransitionConfig(gap_seconds=value)

                with self.assertRaises(ValueError):
                    TransitionConfig(long_cycle_ms=value)

    def test_invalid_counters(self):
        for value in (
            -1,
            UINT64_MAX + 1,
            1.5,
            True
        ):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    self.sample(value, 100)

                with self.assertRaises(ValueError):
                    self.sample(100, value)

    def test_uint64_boundary(self):
        result = classify_transition(
            self.sample(
                UINT64_MAX - 1,
                UINT64_MAX - 7000
            ),
            self.sample(
                UINT64_MAX,
                UINT64_MAX,
                105
            )
        )

        self.assertEqual(result.delta_cycles, 1)
        self.assertEqual(result.delta_runtime_ms, 7000)

    def test_no_automatic_rollover(self):
        result = classify_transition(
            self.sample(UINT64_MAX, UINT64_MAX),
            self.sample(0, 0, 105)
        )

        self.assertEqual(
            result.kind,
            TransitionKind.DISCONTINUITY
        )

    def test_parser_integration(self):
        record = parse_water(
            b'2026-11-30 21:52:08 water height: 7.81" '
            b'sump run time: 1180799.58s '
            b'sump cycles: 180312\n'
        )

        sample = CounterSample.from_record(
            record,
            source_path="2026-11-30/sump_distance.txt",
            source_line=123,
            source_offset=456
        )

        self.assertEqual(sample.cycles, 180312)
        self.assertEqual(sample.runtime_ms, 1180799580)
        self.assertEqual(sample.source_line, 123)
        self.assertEqual(sample.source_offset, 456)

    def test_overflow_text_integration(self):
        record = {
            "cycle_count": None,
            "cycles_overflow_text": str(UINT64_MAX),
            "runtime_ms": None,
            "runtime_overflow_text": str(UINT64_MAX),
            "timestamp_utc": None,
            "timestamp_raw": ""
        }

        sample = CounterSample.from_record(record)

        self.assertEqual(sample.cycles, UINT64_MAX)
        self.assertEqual(sample.runtime_ms, UINT64_MAX)

    def test_historical_restoration_is_only_candidate(self):
        result = classify_transition(
            self.sample(0, 0),
            self.sample(
                67131,
                467935550,
                13319
            )
        )

        self.assertEqual(
            result.kind,
            TransitionKind.MULTIPLE_CYCLES
        )

        # Restoration requires historical state.
        # This classifier must not establish activity.

    def test_historical_long_cycle(self):
        result = classify_transition(
            self.sample(12881, 84029100),
            self.sample(12882, 89653260, 102)
        )

        self.assertEqual(result.delta_runtime_ms, 5624160)

        self.assertIn(
            "long_cycle_candidate",
            result.flags
        )

    def test_historical_aggregate(self):
        result = classify_transition(
            self.sample(12885, 89709890),
            self.sample(12887, 106680110, 29358)
        )

        self.assertEqual(result.delta_cycles, 2)
        self.assertEqual(result.delta_runtime_ms, 16970220)

        self.assertIn("monitoring_gap", result.flags)

    def test_multiple_flags(self):
        result = self.transition(
            1,
            70000,
            120,
            source_gap=True
        )

        self.assertEqual(
            result.flags,
            frozenset({
                "source_gap",
                "monitoring_gap",
                "long_cycle_candidate"
            })
        )


if __name__ == "__main__":
    unittest.main()
