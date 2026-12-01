"""Independent NOAA daily acquisition health policy."""

from monitor.notifications.ntfy import (
    notify,
    NotificationError,
)

FAILURE_THRESHOLD = 3


def update_health(state, sender=notify):
    failures = state.get("consecutive_failures", 0)
    reported = state.get("outage_reported", False)

    if failures >= FAILURE_THRESHOLD and not reported:
        message = (
            f"NOAA daily weather acquisition has failed "
            f"{failures} consecutive times. "
            "Existing weather history remains available."
        )
        title = "SumpPi Daily Weather Failure"
        priority = "high"
        tags = ("warning", "cloud")
        new_reported = True

    elif failures == 0 and reported:
        message = (
            "NOAA daily weather acquisition has recovered."
        )
        title = "SumpPi Daily Weather Recovered"
        priority = "default"
        tags = ("white_check_mark", "cloud")
        new_reported = False

    else:
        return "not_required"

    try:
        sender(
            message,
            title=title,
            channel="development",
            priority=priority,
            tags=tags,
            timeout=5,
            attempts=2,
            retry_delay=1,
        )

    except NotificationError:
        return "delivery_failed"

    state["outage_reported"] = new_reported

    return "accepted"
