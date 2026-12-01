"""Supervise long-running SumpPi background tasks."""

import argparse
import selectors
import signal
import subprocess
import sys
import time
import os

from monitor.notifications.ntfy import notify


def log(message):

    print(
        f"[supervisor] {message}",
        flush=True
    )


def send_notification(message, *, priority="default",
                      tags=()):

    try:

        notify(
            message,
            title="SumpPi Development",
            priority=priority,
            tags=tags,
            timeout=5,
            attempts=2
        )

        log("Notification accepted by server.")

    except Exception as exc:

        # Notification failure must not terminate a task.
        # Avoid logging exceptions that could expose secrets.

        log(
            "Notification failed: "
            + type(exc).__name__
        )


def format_duration(seconds):

    seconds = int(seconds)

    hours, remainder = divmod(seconds, 3600)
    minutes, seconds = divmod(remainder, 60)

    return f"{hours}h {minutes}m {seconds}s"


def supervise(name, command, *, notifications=False,
              stall_seconds=600,
              partial_exit_code=None):

    if partial_exit_code is not None:
        if not 1 <= partial_exit_code <= 125:
            raise ValueError("Invalid partial exit code")


    start = time.monotonic()
    last_output = start
    stall_reported = False

    stop_requested = False
    process = None

    def request_stop(signum, frame):

        nonlocal stop_requested

        stop_requested = True

    previous_handlers = {}

    for sig in (signal.SIGTERM, signal.SIGINT):

        previous_handlers[sig] = signal.signal(
            sig, request_stop
        )

    def alert(message, **kwargs):

        if notifications:
            send_notification(message, **kwargs)

    try:

        log(f"Starting task: {name}")

        if stop_requested:
            return 130

        alert(
            f"{name} started.",
            tags=("hourglass_flowing_sand",)
        )

        if stop_requested:
            return 130

        process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            bufsize=0
        )

        last_output = time.monotonic()
        termination_time = None

        with selectors.DefaultSelector() as selector:

            selector.register(
                process.stdout,
                selectors.EVENT_READ
            )

            while True:

                now = time.monotonic()

                if stop_requested:

                    if termination_time is None:

                        log("Graceful termination requested.")

                        try:
                            os.killpg(
                                process.pid,
                                signal.SIGTERM
                            )
                        except ProcessLookupError:
                            pass

                        termination_time = now

                    elif now - termination_time >= 30:

                        try:
                            os.killpg(
                                process.pid,
                                signal.SIGKILL
                            )
                        except ProcessLookupError:
                            pass

                for key, events in selector.select(
                    timeout=1
                ):

                    data = os.read(
                        key.fileobj.fileno(),
                        65536
                    )

                    if data:

                        sys.stdout.buffer.write(data)
                        sys.stdout.buffer.flush()

                        last_output = time.monotonic()

                        if stall_reported:
                            log("Task output resumed.")
                            stall_reported = False

                    else:

                        selector.unregister(key.fileobj)

                returncode = process.poll()

                if (
                    returncode is not None
                    and not selector.get_map()
                ):
                    break

                quiet_seconds = (
                    time.monotonic() - last_output
                )

                if (
                    returncode is None
                    and not stop_requested
                    and not stall_reported
                    and quiet_seconds >= stall_seconds
                ):

                    stall_reported = True

                    log("Possible task stall detected.")

                    alert(
                        f"{name}: no output for "
                        f"{format_duration(quiet_seconds)}. "
                        "Investigation may be needed.",
                        priority="high",
                        tags=("warning",)
                    )

        elapsed = format_duration(
            time.monotonic() - start
        )

        if stop_requested or returncode == 130:

            log(f"Task stopped after {elapsed}.")
            return 130

        if (
            partial_exit_code is not None
            and returncode == partial_exit_code
        ):
            log(
                f"Task completed with partial results "
                f"after {elapsed}; review required."
            )

            alert(
                f"{name} committed partial results "
                f"after {elapsed}. "
                "Historical coverage requires review.",
                priority="high",
                tags=("warning",)
            )

            return returncode

        if returncode != 0:

            log(
                f"Task failed: exit status {returncode}; "
                f"elapsed {elapsed}."
            )

            return (
                returncode if returncode > 0
                else 128 - returncode
            )

        log(f"Task completed after {elapsed}.")

        alert(
            f"{name} completed successfully "
            f"after {elapsed}.",
            tags=("white_check_mark",)
        )

        return 0

    finally:

        if process is not None:

            if process.poll() is None:

                try:
                    os.killpg(
                        process.pid,
                        signal.SIGKILL
                    )
                except ProcessLookupError:
                    pass

                process.wait()

            if process.stdout is not None:
                process.stdout.close()

        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)


def main():

    parser = argparse.ArgumentParser(
        description="Supervise a long-running SumpPi task"
    )

    parser.add_argument("--name", required=True)

    parser.add_argument(
        "--notify",
        action="store_true"
    )

    parser.add_argument(
        "--stall-seconds",
        type=int,
        default=600
    )

    parser.add_argument(
        "--partial-exit-code",
        type=int,
        default=None,
        help="Child exit code indicating committed partial results"
    )

    parser.add_argument(
        "command",
        nargs=argparse.REMAINDER
    )

    args = parser.parse_args()

    command = args.command

    if command and command[0] == "--":
        command = command[1:]

    if not command:
        parser.error("A task command is required")

    if args.stall_seconds < 1:
        parser.error("Invalid stall interval")

    if args.partial_exit_code is not None:
        if not 1 <= args.partial_exit_code <= 125:
            parser.error("Invalid partial exit code")

    return supervise(
        args.name,
        command,
        notifications=args.notify,
        stall_seconds=args.stall_seconds,
        partial_exit_code=args.partial_exit_code
    )


if __name__ == "__main__":
    raise SystemExit(main())
