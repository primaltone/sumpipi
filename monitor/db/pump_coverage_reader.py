"""Conservative interpretation of candidate pump coverage."""

from collections import defaultdict


def normalize_coverage(intervals, exclusions=()):
    """Return nonoverlapping coverage, retaining boundary barriers.

    Exactly one candidate interval must cover a period.
    Explicit exclusions override candidate coverage.
    Adjacent output intervals are deliberately not merged.
    """
    events = defaultdict(lambda: [0, 0])

    for start, end in intervals:
        if end <= start:
            raise ValueError("Invalid coverage interval")
        events[start][0] += 1
        events[end][0] -= 1

    for start, end in exclusions:
        if end <= start:
            raise ValueError("Invalid exclusion interval")
        events[start][1] += 1
        events[end][1] -= 1

    active = blocked = 0
    previous = None
    result = []

    for epoch in sorted(events):
        if (
            previous is not None
            and epoch > previous
            and active == 1
            and blocked == 0
        ):
            result.append((previous, epoch))

        delta, exclusion_delta = events[epoch]
        active += delta
        blocked += exclusion_delta
        previous = epoch

    return result


def evaluate_coverage(intervals, start, end):
    """Evaluate a half-open requested time range.

    Input must be normalized, sorted and nonoverlapping.
    Full coverage requires one uninterrupted interval.
    """
    if end <= start:
        raise ValueError("Invalid requested range")

    covered = 0
    complete = False
    previous_end = None

    for left, right in intervals:
        if right <= left:
            raise ValueError("Invalid coverage interval")
        if previous_end is not None and left < previous_end:
            raise ValueError("Coverage is not normalized")
        previous_end = right

        covered += max(
            0, min(right, end) - max(left, start)
        )

        if left <= start and right >= end:
            complete = True

    return {
        "coverage_status": (
            "complete" if complete else
            "partial" if covered else
            "unknown"
        ),
        "covered_seconds": covered,
        "requested_seconds": end - start,
    }
