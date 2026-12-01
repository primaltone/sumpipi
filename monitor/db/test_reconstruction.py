import unittest

from monitor.db.counters import CounterSample
from monitor.db.reconstruction import (
    CounterReconstructor,
    ReconstructionKind
)


class ReconstructionTests(unittest.TestCase):

    def setUp(self):
        self.engine = CounterReconstructor()
        self.timestamp = 100

    def observe(self, cycles, runtime, **kwargs):
        self.timestamp += 5

        return self.engine.observe(
            CounterSample(
                cycles,
                runtime,
                self.timestamp
            ),
            **kwargs
        )

    def test_initial_baseline(self):
        result = self.observe(100, 700000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.BASELINE
        )

        self.assertEqual(result.total_cycles, 0)
        self.assertEqual(result.total_runtime_ms, 0)
        self.assertEqual(result.segment_id, 1)

    def test_unchanged(self):
        self.observe(100, 700000)
        result = self.observe(100, 700000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.UNCHANGED
        )

        self.assertEqual(result.added_cycles, 0)

    def test_single_cycle(self):
        self.observe(100, 700000)
        result = self.observe(101, 706840)

        self.assertEqual(
            result.kind,
            ReconstructionKind.SINGLE_CYCLE
        )

        self.assertEqual(result.total_cycles, 1)
        self.assertEqual(result.total_runtime_ms, 6840)

    def test_multiple_cycles(self):
        self.observe(100, 700000)
        result = self.observe(103, 721000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.MULTIPLE_CYCLES
        )

        self.assertEqual(result.added_cycles, 3)
        self.assertEqual(result.added_runtime_ms, 21000)

    def test_long_cycle_preserved(self):
        self.observe(12881, 84029100)
        result = self.observe(12882, 89653260)

        self.assertEqual(result.added_runtime_ms, 5624160)

        self.assertIn(
            "long_cycle_candidate",
            result.flags
        )

    def test_reset(self):
        self.observe(100, 700000)
        result = self.observe(0, 0)

        self.assertEqual(
            result.kind,
            ReconstructionKind.RESET
        )

        self.assertEqual(result.total_cycles, 0)
        self.assertEqual(result.segment_id, 2)

    def test_exact_restoration(self):
        self.observe(100, 700000)
        self.observe(0, 0)

        result = self.observe(100, 700000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.RESTORATION
        )

        self.assertEqual(result.added_cycles, 0)
        self.assertEqual(result.added_runtime_ms, 0)

    def test_activity_after_restoration(self):
        self.observe(100, 700000)
        self.observe(0, 0)
        self.observe(100, 700000)

        result = self.observe(101, 707000)

        self.assertEqual(result.total_cycles, 1)
        self.assertEqual(result.total_runtime_ms, 7000)

    def test_post_reset_activity(self):
        self.observe(100, 700000)
        self.observe(0, 0)

        result = self.observe(2, 14000)

        self.assertEqual(result.added_cycles, 2)

        self.assertIn(
            "post_reset_activity_candidate",
            result.flags
        )

    def test_historical_april_2020(self):
        self.observe(67131, 467935550)
        self.observe(0, 0)

        restoration = self.observe(
            67131, 467935550
        )

        self.assertEqual(
            restoration.kind,
            ReconstructionKind.RESTORATION
        )

        self.observe(67307, 470042450)
        self.observe(0, 0)

        result = self.observe(75, 462010)

        self.assertEqual(result.total_cycles, 251)

        self.assertEqual(
            result.total_runtime_ms,
            2568910
        )

    def test_repeated_zero_before_restoration(self):
        self.observe(100, 700000)
        self.observe(0, 0)
        self.observe(0, 0)
        self.observe(0, 0)

        result = self.observe(100, 700000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.RESTORATION
        )

    def test_restoration_after_new_activity(self):
        self.observe(100, 700000)
        self.observe(0, 0)
        self.observe(1, 7000)

        result = self.observe(100, 700000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.REVIEW_REQUIRED
        )

        self.assertIn(
            "ambiguous_restoration",
            result.flags
        )

        self.assertEqual(result.total_cycles, 1)

    def test_partial_restoration(self):
        self.observe(100, 700000)
        self.observe(0, 0)

        result = self.observe(100, 699000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.REVIEW_REQUIRED
        )

    def test_overshooting_restoration(self):
        self.observe(100, 700000)
        self.observe(0, 0)

        result = self.observe(101, 707000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.REVIEW_REQUIRED
        )

        self.assertEqual(result.total_cycles, 0)

    def test_nonzero_decrease(self):
        self.observe(100, 700000)
        result = self.observe(50, 350000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.REVIEW_REQUIRED
        )

        self.assertTrue(self.engine.suspended)

    def test_inconsistent_counters(self):
        self.observe(100, 700000)
        result = self.observe(101, 700000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.REVIEW_REQUIRED
        )

        self.assertTrue(self.engine.suspended)

    def test_nested_reset(self):
        self.observe(100, 700000)
        self.observe(0, 0)
        self.observe(2, 14000)

        result = self.observe(0, 0)

        self.assertEqual(
            result.kind,
            ReconstructionKind.REVIEW_REQUIRED
        )

        self.assertIn("nested_reset", result.flags)

    def test_suspension_blocks_activity(self):
        self.observe(100, 700000)
        self.observe(101, 700000)

        result = self.observe(102, 707000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.SUSPENDED
        )

        self.assertEqual(result.total_cycles, 0)

    def test_explicit_rebaseline(self):
        self.observe(100, 700000)
        self.observe(101, 707000)
        self.observe(50, 350000)

        result = self.engine.rebaseline(
            CounterSample(60, 420000, 200)
        )

        self.assertEqual(
            result.kind,
            ReconstructionKind.REBASELINE
        )

        self.assertEqual(result.total_cycles, 1)
        self.assertFalse(self.engine.suspended)

        self.timestamp = 200
        result = self.observe(61, 427000)

        self.assertEqual(result.total_cycles, 2)
        self.assertEqual(result.total_runtime_ms, 14000)

    def test_source_gap_preserved(self):
        self.observe(100, 700000)

        result = self.observe(
            103, 721000, source_gap=True
        )

        self.assertEqual(result.added_cycles, 3)

        self.assertIn(
            "activity_across_source_gap",
            result.flags
        )

    def test_backward_timestamp_preserved(self):
        self.observe(100, 700000)

        result = self.engine.observe(
            CounterSample(101, 707000, 50)
        )

        self.assertEqual(result.added_cycles, 1)

        self.assertIn(
            "activity_time_uncertain",
            result.flags
        )

    def test_unresolved_timestamp(self):
        self.observe(100, 700000)

        result = self.engine.observe(
            CounterSample(101, 707000)
        )

        self.assertEqual(result.added_cycles, 1)
        self.assertIn("unresolved_time", result.flags)

    def test_totals_preserved_across_reset(self):
        self.observe(100, 700000)
        self.observe(101, 707000)
        self.observe(0, 0)

        result = self.observe(2, 14000)

        self.assertEqual(result.total_cycles, 3)
        self.assertEqual(result.total_runtime_ms, 21000)


    def test_confirm_permanent_reset(self):
        self.observe(100, 700000)
        self.observe(0, 0)

        result = self.engine.confirm_permanent_reset(
            reason="Historical evidence confirms reset"
        )

        self.assertEqual(
            result.kind,
            ReconstructionKind.RESET_CONFIRMED
        )

        self.assertIsNone(self.engine.reset_anchor)
        self.assertEqual(result.segment_id, 2)
        self.assertEqual(result.total_cycles, 0)

        self.assertIn(
            "permanent_reset_confirmed",
            result.flags
        )

    def test_confirm_after_post_reset_activity(self):
        self.observe(100, 700000)
        self.observe(0, 0)
        self.observe(5, 35000)

        result = self.engine.confirm_permanent_reset(
            reason="Confirmed permanent reset"
        )

        self.assertEqual(result.total_cycles, 5)
        self.assertEqual(result.total_runtime_ms, 35000)
        self.assertEqual(result.added_cycles, 0)
        self.assertEqual(result.added_runtime_ms, 0)

    def test_cross_previous_anchor_after_confirmation(self):
        self.observe(100, 700000)
        self.observe(0, 0)
        self.observe(99, 693000)

        self.engine.confirm_permanent_reset(
            reason="Permanent reset"
        )

        result = self.observe(100, 700000)

        self.assertEqual(
            result.kind,
            ReconstructionKind.SINGLE_CYCLE
        )

        self.assertEqual(result.total_cycles, 100)
        self.assertFalse(self.engine.suspended)

        result = self.observe(101, 707000)

        self.assertEqual(result.total_cycles, 101)

    def test_second_permanent_reset(self):
        self.observe(100, 700000)
        self.observe(0, 0)

        self.engine.confirm_permanent_reset(
            reason="First permanent reset"
        )

        self.observe(10, 70000)

        result = self.observe(0, 0)

        self.assertEqual(
            result.kind,
            ReconstructionKind.RESET
        )

        self.engine.confirm_permanent_reset(
            reason="Second permanent reset"
        )

        result = self.observe(3, 21000)

        self.assertEqual(result.total_cycles, 13)
        self.assertEqual(result.total_runtime_ms, 91000)
        self.assertEqual(result.segment_id, 3)

    def test_confirmation_without_reset(self):
        self.observe(100, 700000)

        with self.assertRaises(RuntimeError):
            self.engine.confirm_permanent_reset(
                reason="No reset exists"
            )

    def test_confirmation_requires_reason(self):
        self.observe(100, 700000)
        self.observe(0, 0)

        for reason in ("", "   ", None, 123):
            with self.subTest(reason=reason):
                with self.assertRaises(ValueError):
                    self.engine.confirm_permanent_reset(
                        reason=reason
                    )

        self.assertIsNotNone(self.engine.reset_anchor)

    def test_confirmation_while_suspended(self):
        self.observe(100, 700000)
        self.observe(0, 0)
        self.observe(101, 707000)

        self.assertTrue(self.engine.suspended)

        with self.assertRaises(RuntimeError):
            self.engine.confirm_permanent_reset(
                reason="Ambiguous sequence"
            )

    def test_confirmation_cannot_be_repeated(self):
        self.observe(100, 700000)
        self.observe(0, 0)

        self.engine.confirm_permanent_reset(
            reason="Permanent reset"
        )

        with self.assertRaises(RuntimeError):
            self.engine.confirm_permanent_reset(
                reason="Already confirmed"
            )

    def test_historical_permanent_reset_sequence(self):
        self.observe(67131, 467935550)
        self.observe(0, 0)
        self.observe(67131, 467935550)
        self.observe(67307, 470042450)
        self.observe(0, 0)
        self.observe(75, 462010)

        self.engine.confirm_permanent_reset(
            reason="April 2020 permanent reset"
        )

        result = self.observe(180312, 1180799580)

        self.assertEqual(result.total_cycles, 180488)
        self.assertEqual(
            result.total_runtime_ms,
            1182906480
        )

        self.assertFalse(self.engine.suspended)

    def test_confirmed_activity_not_provisional(self):
        self.observe(100, 700000)
        self.observe(0, 0)

        self.engine.confirm_permanent_reset(
            reason="Permanent reset"
        )

        result = self.observe(1, 7000)

        self.assertNotIn(
            "post_reset_activity_candidate",
            result.flags
        )


if __name__ == "__main__":
    unittest.main()
