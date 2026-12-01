"""Report unsuccessful systemd task termination."""

import argparse
import os

from monitor.tasks.supervisor import (
    log,
    send_notification
)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument("--name", required=True)

    parser.add_argument(
        "--notify",
        action="store_true"
    )

    args = parser.parse_args()

    result = os.environ.get(
        "SERVICE_RESULT", "unknown"
    )

    exit_code = os.environ.get(
        "EXIT_CODE", "unknown"
    )

    exit_status = os.environ.get(
        "EXIT_STATUS", "unknown"
    )

    log(
        f"Service result={result}; "
        f"exit code={exit_code}; "
        f"exit status={exit_status}"
    )

    if result == "success":
        return 0

    if exit_status in ("130", "TERM", "INT"):

        message = (
            f"{args.name} was stopped. "
            "Check task status before resuming."
        )

    else:

        message = (
            f"{args.name} failed or was interrupted. "
            f"Service result: {result}; "
            f"exit status: {exit_status}. "
            "Attention required."
        )

    if args.notify:

        send_notification(
            message,
            priority="high",
            tags=("warning",)
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
