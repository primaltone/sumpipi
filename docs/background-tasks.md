# Background tasks and phone notifications

Long-running SumpPi operations use systemd rather than
depending on an interactive SSH session.

## Components

- monitor/tasks/supervisor.py: task execution, output
  forwarding, graceful termination and stall warnings.
- monitor/tasks/outcome.py: systemd termination reporting.
- monitor/notifications/ntfy.py: HTTPS push notifications.
- monitor/systemd/sumppi-import.service: historical importer.

## Notification configuration

Development topic configuration is stored outside Git:

    ~/.config/sumppi/ntfy-development-topic

The file must not be accessible to other users.

The hosted ntfy topic uses a randomly generated name.
This is not authenticated access control.

Notifications are opt-in for individual tasks.
Start, completion, failure, manual termination and
possible stalls generate notifications. Routine
progress does not.

Notification failures must not terminate database work.

## Historical import

Start:

    sudo systemctl start sumppi-import.service

Status:

    systemctl status sumppi-import.service

Follow persistent output:

    tail -f ~/logs/tasks/historical-import.log

Stop gracefully:

    sudo systemctl stop sumppi-import.service

Resume:

    sudo systemctl start sumppi-import.service

The importer uses transactional checkpoints and
resumes from committed source offsets.

The current day's active logs are excluded.
Original ASCII logs are retained.

The service does not automatically start at boot
or automatically restart following a failure.

## Validation

Successful completion, SSH disconnection, simulated
failure, stall recovery and manual termination were
tested on December 1, 2026.

All seven failure/stall/termination test notifications
were received on the phone.

Production acquisition remained active without restarts.

## Limitations

A stall warning indicates absence of task output,
not necessarily absence of useful work.

The supervisor cannot report complete host power loss
or network isolation. External heartbeat monitoring
is a separate requirement.

Pump activity reconstruction is a separate operation.
Unlike raw import, reconstruction currently requires
restarting its transaction following interruption.
