"""Lightweight HTTPS push notifications for SumpPi."""

import argparse
import re
import sys
import time

from pathlib import Path
from urllib.request import Request, urlopen
from urllib.error import HTTPError, URLError


CONFIG_DIR = Path.home() / ".config/sumppi"

SERVER = "https://ntfy.sh"

TOPIC_PATTERN = re.compile(r"[A-Za-z0-9_-]{1,64}")

CHANNELS = ("development", "operations")

PRIORITIES = ("min", "low", "default", "high", "urgent")


class NotificationError(RuntimeError):
    """Notification configuration or delivery failure."""


def load_topic(channel="development"):

    if channel not in CHANNELS:
        raise NotificationError("Invalid notification channel")

    path = CONFIG_DIR / f"ntfy-{channel}-topic"

    try:
        if path.stat().st_mode & 0o077:
            raise NotificationError(
                "Notification configuration permissions are too broad"
            )

        topic = path.read_text(
            encoding="utf-8"
        ).strip()

    except OSError:
        raise NotificationError(
            "Notification configuration unavailable"
        ) from None

    if not TOPIC_PATTERN.fullmatch(topic):
        raise NotificationError(
            "Invalid notification topic configuration"
        )

    return topic


def notify(
    message,
    *,
    title="SumpPi",
    channel="development",
    priority="default",
    tags=(),
    timeout=10,
    attempts=3,
    retry_delay=2
):
    """Send a notification or raise NotificationError."""

    if priority not in PRIORITIES:
        raise NotificationError("Invalid notification priority")

    if not isinstance(attempts, int) or not 1 <= attempts <= 5:
        raise NotificationError("Invalid retry attempt count")

    if not 0 < timeout <= 60 or not 0 <= retry_delay <= 60:
        raise NotificationError("Invalid notification timing")

    if not isinstance(message, str) or not message.strip():
        raise NotificationError("Notification message is empty")

    body = message.encode("utf-8")

    if len(body) > 4096:
        raise NotificationError("Notification message is too large")

    if (
        not isinstance(title, str)
        or not title
        or len(title) > 200
        or not title.isascii()
        or any(ord(c) < 32 or ord(c) == 127 for c in title)
    ):
        raise NotificationError("Invalid notification title")

    if any(
        not isinstance(tag, str)
        or not re.fullmatch(r"[A-Za-z0-9_+-]+", tag)
        for tag in tags
    ):
        raise NotificationError("Invalid notification tags")

    topic = load_topic(channel)

    headers = {
        "Title": title,
        "Priority": priority,
        "Content-Type": "text/plain; charset=utf-8",
        "User-Agent": "SumpPi/1.0"
    }

    if tags:
        headers["Tags"] = ",".join(tags)

    request = Request(
        f"{SERVER}/{topic}",
        data=body,
        headers=headers,
        method="POST"
    )

    for attempt in range(1, attempts + 1):

        try:
            with urlopen(
                request,
                timeout=timeout
            ) as response:

                if 200 <= response.status < 300:
                    return True

                failure = "Unexpected HTTP response"

        except HTTPError as exc:

            code = exc.code
            exc.close()

            failure = f"HTTP {code}"

            if code < 500 and code not in (408, 429):
                raise NotificationError(
                    f"Notification rejected: HTTP {code}"
                ) from None

        except (URLError, TimeoutError, OSError):
            failure = "Network communication failure"

        if attempt < attempts:
            time.sleep(retry_delay)

    raise NotificationError(
        f"Notification failed after {attempts} attempts: "
        f"{failure}"
    )


def main():

    parser = argparse.ArgumentParser(
        description="Send a SumpPi push notification"
    )

    parser.add_argument("message")

    parser.add_argument(
        "--title",
        default="SumpPi Development"
    )

    parser.add_argument(
        "--channel",
        choices=CHANNELS,
        default="development"
    )

    parser.add_argument(
        "--priority",
        choices=PRIORITIES,
        default="default"
    )

    parser.add_argument(
        "--tag",
        action="append",
        default=[]
    )

    args = parser.parse_args()

    try:

        notify(
            args.message,
            title=args.title,
            channel=args.channel,
            priority=args.priority,
            tags=args.tag
        )

    except NotificationError as exc:

        print(
            f"Notification error: {exc}",
            file=sys.stderr
        )

        return 1

    print("Notification accepted by server.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
