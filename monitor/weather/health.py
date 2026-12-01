"""Weather acquisition health notification policy."""

from monitor.notifications.ntfy import notify, NotificationError

FAILURE_THRESHOLD = 3


def update_health(state, sender=notify):
    """Update notification state and return delivery outcome."""

    failures = state.get("consecutive_failures", 0)
    reported = state.get("outage_reported", False)

    if failures >= FAILURE_THRESHOLD and not reported:
        message = (
            f"NWS forecast acquisition has failed "
            f"{failures} consecutive times. "
            "Weather predictions may be unavailable or stale. "
            "Sump monitoring is independent of this service."
        )
        title = "SumpPi Weather Acquisition Failure"
        priority = "high"
        tags = ("warning", "cloud")
        new_reported = True

    elif failures == 0 and reported:
        message = (
            "NWS forecast acquisition has recovered. "
            "Weather forecast archival has resumed."
        )
        title = "SumpPi Weather Acquisition Recovered"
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

    except NotificationError as exc:
        print(f"Weather notification failed: {exc}", flush=True)
        return "delivery_failed"

    state["outage_reported"] = new_reported

    return "accepted"
