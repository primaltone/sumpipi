"""Conservative reconstruction of recorded pump activity."""

from dataclasses import dataclass
from enum import Enum

from monitor.db.counters import (
    CounterSample,
    CounterTransition,
    TransitionConfig,
    TransitionKind,
    classify_transition
)


class ReconstructionKind(str, Enum):
    BASELINE = "baseline"
    UNCHANGED = "unchanged"
    SINGLE_CYCLE = "single_cycle"
    MULTIPLE_CYCLES = "multiple_cycles"
    RESET = "reset"
    RESET_CONFIRMED = "reset_confirmed"
    RESTORATION = "restoration"
    REVIEW_REQUIRED = "review_required"
    SUSPENDED = "suspended"
    REBASELINE = "rebaseline"


@dataclass(frozen=True, slots=True)
class ReconstructionResult:
    kind: ReconstructionKind
    transition: CounterTransition
    segment_id: int
    added_cycles: int
    added_runtime_ms: int
    total_cycles: int
    total_runtime_ms: int
    flags: frozenset[str]


class CounterReconstructor:
    """Track observed activity without counting known restorations.

    Process records in original source order.

    Totals exclude the initial baseline and unresolved
    discontinuities. They are reconstructed observations,
    not independently verified physical pump activity.
    """

    def __init__(self, config=None):
        self.config = config or TransitionConfig()

        self.previous = None
        self.segment_id = 0

        self.total_cycles = 0
        self.total_runtime_ms = 0

        self.suspended = False

        # Retain the counter pair immediately before
        # the most recent reset to zero.
        self.reset_anchor = None

        self.post_reset_activity = False

    @staticmethod
    def counter_pair(sample):
        return sample.cycles, sample.runtime_ms

    def result(
        self,
        kind,
        transition,
        *,
        cycles=0,
        runtime_ms=0,
        extra_flags=()
    ):
        self.total_cycles += cycles
        self.total_runtime_ms += runtime_ms

        return ReconstructionResult(
            kind=kind,
            transition=transition,
            segment_id=self.segment_id,
            added_cycles=cycles,
            added_runtime_ms=runtime_ms,
            total_cycles=self.total_cycles,
            total_runtime_ms=self.total_runtime_ms,
            flags=(
                transition.flags
                | frozenset(extra_flags)
            )
        )

    def observe(self, sample, *, source_gap=False):
        transition = classify_transition(
            self.previous,
            sample,
            config=self.config,
            source_gap=source_gap
        )

        previous = self.previous
        self.previous = sample

        if self.suspended:
            return self.result(
                ReconstructionKind.SUSPENDED,
                transition,
                extra_flags=("unresolved_discontinuity",)
            )

        if transition.kind == TransitionKind.BASELINE:
            self.segment_id = 1

            return self.result(
                ReconstructionKind.BASELINE,
                transition
            )

        if transition.kind == TransitionKind.UNCHANGED:
            return self.result(
                ReconstructionKind.UNCHANGED,
                transition
            )

        if transition.kind == TransitionKind.INCONSISTENT:
            self.suspended = True

            return self.result(
                ReconstructionKind.REVIEW_REQUIRED,
                transition,
                extra_flags=("inconsistent_counters",)
            )

        if transition.kind == TransitionKind.DISCONTINUITY:

            if (
                sample.cycles != 0
                or sample.runtime_ms != 0
            ):
                self.suspended = True

                return self.result(
                    ReconstructionKind.REVIEW_REQUIRED,
                    transition,
                    extra_flags=("nonzero_counter_decrease",)
                )

            if self.reset_anchor is not None:
                # Nested resets can make segment
                # identity ambiguous.
                self.suspended = True

                return self.result(
                    ReconstructionKind.REVIEW_REQUIRED,
                    transition,
                    extra_flags=("nested_reset",)
                )

            self.reset_anchor = (
                self.counter_pair(previous)
            )

            self.post_reset_activity = False
            self.segment_id += 1

            return self.result(
                ReconstructionKind.RESET,
                transition,
                extra_flags=("reset_candidate",)
            )

        # Only positive paired counter changes remain.

        if self.reset_anchor is not None:

            anchor_cycles, anchor_runtime = (
                self.reset_anchor
            )

            if (
                self.counter_pair(sample)
                == self.reset_anchor
            ):
                if self.post_reset_activity:
                    self.suspended = True

                    return self.result(
                        ReconstructionKind.REVIEW_REQUIRED,
                        transition,
                        extra_flags=(
                            "ambiguous_restoration",
                        )
                    )

                self.reset_anchor = None
                self.segment_id += 1

                return self.result(
                    ReconstructionKind.RESTORATION,
                    transition,
                    extra_flags=(
                        "exact_counter_restoration_candidate",
                    )
                )

            if (
                sample.cycles >= anchor_cycles
                or sample.runtime_ms >= anchor_runtime
            ):
                # A partial or overshooting restoration
                # cannot safely be treated as activity.
                self.suspended = True

                return self.result(
                    ReconstructionKind.REVIEW_REQUIRED,
                    transition,
                    extra_flags=(
                        "possible_counter_restoration",
                    )
                )

            self.post_reset_activity = True

        flags = set()

        if self.reset_anchor is not None:
            flags.add("post_reset_activity_candidate")

        if source_gap:
            flags.add("activity_across_source_gap")

        if "out_of_order" in transition.flags:
            flags.add("activity_time_uncertain")

        if transition.kind == TransitionKind.SINGLE_CYCLE:
            kind = ReconstructionKind.SINGLE_CYCLE

        else:
            kind = ReconstructionKind.MULTIPLE_CYCLES

        return self.result(
            kind,
            transition,
            cycles=transition.delta_cycles,
            runtime_ms=transition.delta_runtime_ms,
            extra_flags=flags
        )

    def confirm_permanent_reset(self, *, reason):
        """Explicitly confirm the pending reset.

        Confirmation is an external resolution decision,
        not an inference made from counter magnitude.

        Preserve accumulated activity and the current
        segment. Retire the previous counter anchor.
        """

        if not isinstance(reason, str) or not reason.strip():
            raise ValueError("Reset confirmation requires a reason")

        if self.suspended:
            raise RuntimeError("Reconstruction is suspended")

        if self.reset_anchor is None:
            raise RuntimeError("No pending reset")

        transition = classify_transition(
            self.previous,
            self.previous,
            config=self.config
        )

        self.reset_anchor = None
        self.post_reset_activity = False

        return self.result(
            ReconstructionKind.RESET_CONFIRMED,
            transition,
            extra_flags=("permanent_reset_confirmed",)
        )

    def rebaseline(self, sample):
        """Explicitly resume after external discontinuity review.

        Preserve accumulated totals. Do not count the
        difference between the old and new baselines.
        """

        transition = classify_transition(
            None,
            sample,
            config=self.config
        )

        self.previous = sample
        self.segment_id += 1
        self.suspended = False
        self.reset_anchor = None
        self.post_reset_activity = False

        return self.result(
            ReconstructionKind.REBASELINE,
            transition,
            extra_flags=("explicit_rebaseline",)
        )
