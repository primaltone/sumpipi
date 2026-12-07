"""Append-aware ingestion of recent sensor logs."""

import hashlib
import io
import os
import stat
from pathlib import Path

from monitor.db.batches import (
    DEFAULT_BATCH_SIZE,
    CheckpointError,
    get_checkpoint,
    insert_batch,
)
from monitor.db.sources import SourceChangedError
from monitor.db.importer import MAX_SOURCE_BYTES


def digest(data):
    return hashlib.sha256(data).hexdigest()


def initialize_incremental(db):
    with db:
        db.execute("""
            CREATE TABLE IF NOT EXISTS incremental_sources (
                source_id INTEGER PRIMARY KEY
                    REFERENCES source_files(id),
                device INTEGER NOT NULL,
                inode INTEGER NOT NULL
            ) STRICT
        """)


def snapshot(path, *, durable=False):
    """Read a bounded prefix while permitting append activity.

    Production checkpoints may only consume durable bytes. Sync the open
    file and its directory entries before validating the snapshot identity.
    """
    fd = os.open(
        path,
        os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK
    )

    with os.fdopen(fd, "rb") as stream:
        before = os.fstat(stream.fileno())

        if not stat.S_ISREG(before.st_mode):
            raise SourceChangedError("Not a regular file")

        if before.st_size > MAX_SOURCE_BYTES:
            raise ValueError("Source exceeds size limit")

        data = stream.read(before.st_size)
        if durable:
            os.fsync(stream.fileno())
            for directory in (path.parent, path.parent.parent):
                directory_fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
        after = os.fstat(stream.fileno())
        current = path.lstat()

        identity = (before.st_dev, before.st_ino)

        if (
            len(data) != before.st_size
            or after.st_size < before.st_size
            or current.st_size < before.st_size
            or (current.st_dev, current.st_ino) != identity
            or (
                after.st_size == before.st_size
                and after.st_mtime_ns != before.st_mtime_ns
            )
        ):
            raise SourceChangedError(
                "Source changed during snapshot"
            )

    return data, before


def prepare_incremental(db, root, relative_path, sensor):
    if db.in_transaction:
        raise CheckpointError("Unexpected transaction")

    relative = Path(relative_path)

    if (
        relative.is_absolute()
        or len(relative.parts) != 2
        or ".." in relative.parts
    ):
        raise ValueError("Invalid source path")

    expected_name = {
        "water": "sump_distance.txt",
        "environment": "temp_humidity.txt",
    }[sensor]

    if relative.name != expected_name:
        raise ValueError("Sensor filename mismatch")

    path = Path(root) / relative
    data, info = snapshot(path, durable=True)

    # Never consume an unfinished physical record.
    end = data.rfind(b"\n") + 1
    complete_data = data[:end]

    initialize_incremental(db)

    changed = False

    with db:
        db.execute("BEGIN IMMEDIATE")

        row = db.execute("""
            SELECT s.id, s.sensor_type, s.log_date,
                   s.size_bytes, s.sha256,
                   s.import_status, s.imported_bytes,
                   i.device, i.inode
            FROM source_files s
            LEFT JOIN incremental_sources i
                ON i.source_id = s.id
            WHERE s.relative_path = ?
        """, (str(relative),)).fetchone()

        if row is None:
            cursor = db.execute("""
                INSERT INTO source_files (
                    relative_path, sensor_type,
                    log_date, size_bytes, mtime_ns,
                    sha256
                ) VALUES (?, ?, ?, ?, ?, ?)
            """, (
                str(relative), sensor,
                relative.parts[0], end,
                info.st_mtime_ns,
                digest(complete_data),
            ))

            source_id = cursor.lastrowid

            db.execute("""
                INSERT INTO incremental_sources
                VALUES (?, ?, ?)
            """, (
                source_id, info.st_dev, info.st_ino
            ))

        else:
            (
                source_id, old_sensor, old_date,
                old_size, old_hash, status,
                offset, device, inode
            ) = row

            if device is None:
                raise CheckpointError(
                    "Source belongs to historical importer"
                )

            if status in ("changed", "error"):
                raise SourceChangedError(
                    "Source requires review"
                )

            changed = (
                old_sensor != sensor
                or old_date != relative.parts[0]
                or (device, inode)
                   != (info.st_dev, info.st_ino)
                or end < old_size
                or offset > old_size
                or digest(data[:old_size]) != old_hash
                or (
                    offset > 0
                    and data[offset - 1] != 10
                )
            )

            if changed:
                db.execute("""
                    UPDATE source_files
                    SET import_status = 'changed',
                        updated_at = CURRENT_TIMESTAMP
                    WHERE id = ?
                """, (source_id,))

            elif end > old_size:
                db.execute("""
                    UPDATE source_files
                    SET size_bytes = ?,
                        mtime_ns = ?,
                        sha256 = ?,
                        import_status = 'partial',
                        updated_at = CURRENT_TIMESTAMP
                    WHERE id = ?
                """, (
                    end, info.st_mtime_ns,
                    digest(complete_data), source_id
                ))

    if changed:
        raise SourceChangedError(str(relative))

    return source_id, complete_data


def import_incremental(
    db, root, relative_path, sensor, *,
    batch_size=DEFAULT_BATCH_SIZE,
    should_stop=None,
):
    if (
        type(batch_size) is not int
        or not 1 <= batch_size <= 50000
    ):
        raise ValueError("Invalid batch size")

    should_stop = should_stop or (lambda: False)

    source_id, data = prepare_incremental(
        db, root, relative_path, sensor
    )

    cp = get_checkpoint(db, source_id)
    initial = cp.imported_lines

    with io.BytesIO(data) as stream:
        stream.seek(cp.imported_bytes)

        while cp.status != "complete":
            if should_stop():
                break

            records = []

            for _ in range(batch_size):
                raw = stream.readline()

                if not raw:
                    break

                records.append(raw)

            insert_batch(db, cp, records)
            cp = get_checkpoint(db, source_id)

            if cp.imported_bytes != stream.tell():
                raise CheckpointError(
                    "Stream/checkpoint mismatch"
                )

    return cp.imported_lines - initial
