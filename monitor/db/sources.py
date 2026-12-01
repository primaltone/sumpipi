"""Persistent historical source registration."""

from dataclasses import dataclass
import hashlib
import os
import stat


HASH_BLOCK_SIZE = 256 * 1024


class SourceChangedError(RuntimeError):
    """Source no longer matches its expected identity."""


@dataclass(frozen=True, slots=True)
class RegistrationResult:
    source_id: int
    status: str
    created: bool


def metadata_matches(source, metadata):
    return (
        stat.S_ISREG(metadata.st_mode)
        and source.size_bytes == metadata.st_size
        and source.mtime_ns == metadata.st_mtime_ns
        and source.device == metadata.st_dev
        and source.inode == metadata.st_ino
    )


def fingerprint_source(source):
    """Hash a closed file and verify its identity."""

    flags = (
        os.O_RDONLY
        | os.O_NOFOLLOW
        | os.O_NONBLOCK
    )

    fd = os.open(source.path, flags)

    with os.fdopen(fd, "rb") as stream:

        before = os.fstat(stream.fileno())

        if not metadata_matches(source, before):
            raise SourceChangedError(
                f"Source changed before hashing: "
                f"{source.relative_path}"
            )

        digest = hashlib.sha256()
        remaining = source.size_bytes

        while remaining:

            block = stream.read(
                min(HASH_BLOCK_SIZE, remaining)
            )

            if not block:
                raise SourceChangedError(
                    f"Unexpected EOF: "
                    f"{source.relative_path}"
                )

            digest.update(block)
            remaining -= len(block)

        if stream.read(1):
            raise SourceChangedError(
                f"Source grew during hashing: "
                f"{source.relative_path}"
            )

        after = os.fstat(stream.fileno())

        if not metadata_matches(source, after):
            raise SourceChangedError(
                f"Source changed during hashing: "
                f"{source.relative_path}"
            )

        current = source.path.lstat()

        if not metadata_matches(source, current):
            raise SourceChangedError(
                f"Source path was replaced: "
                f"{source.relative_path}"
            )

    return digest.hexdigest()


def register_source(db, source):
    """Register source metadata without importing data.

    Transaction ownership belongs to the caller.
    Existing checkpoints are never reset automatically.
    """

    existing = db.execute("""
        SELECT id, sensor_type, log_date,
               size_bytes, mtime_ns, import_status
        FROM source_files
        WHERE relative_path = ?
    """, (source.relative_path,)).fetchone()

    if existing is None:

        cursor = db.execute("""
            INSERT INTO source_files (
                relative_path,
                sensor_type,
                log_date,
                size_bytes,
                mtime_ns
            ) VALUES (?, ?, ?, ?, ?)
        """, (
            source.relative_path,
            source.sensor_type,
            source.log_date,
            source.size_bytes,
            source.mtime_ns,
        ))

        return RegistrationResult(
            cursor.lastrowid,
            "pending",
            True
        )

    (
        source_id,
        sensor_type,
        log_date,
        size_bytes,
        mtime_ns,
        status
    ) = existing

    if (
        sensor_type != source.sensor_type
        or log_date != source.log_date
        or size_bytes != source.size_bytes
        or mtime_ns != source.mtime_ns
    ):

        db.execute("""
            UPDATE source_files
            SET import_status = 'changed',
                updated_at = CURRENT_TIMESTAMP
            WHERE id = ?
        """, (source_id,))

        status = "changed"

    return RegistrationResult(
        source_id,
        status,
        False
    )


def verify_fingerprint(db, source_id, source):
    """Verify or establish a source fingerprint.

    Return False and mark the source changed if its
    identity or fingerprint no longer matches.

    The caller must commit the changed status before
    aborting subsequent import processing.
    """

    row = db.execute("""
        SELECT relative_path, sensor_type,
               log_date, size_bytes, mtime_ns,
               sha256, import_status, imported_bytes,
               imported_lines
        FROM source_files
        WHERE id = ?
    """, (source_id,)).fetchone()

    if row is None:
        raise KeyError(source_id)

    (
        relative_path,
        sensor_type,
        log_date,
        size_bytes,
        mtime_ns,
        expected,
        status,
        imported_bytes,
        imported_lines
    ) = row

    if status == "changed":
        return False

    if (
        relative_path != source.relative_path
        or sensor_type != source.sensor_type
        or log_date != source.log_date
    ):
        raise ValueError("Source identity mismatch")

    def mark_changed():
        db.execute("""
            UPDATE source_files
            SET import_status = 'changed',
                updated_at = CURRENT_TIMESTAMP
            WHERE id = ?
        """, (source_id,))
        return False

    if (
        size_bytes != source.size_bytes
        or mtime_ns != source.mtime_ns
    ):
        return mark_changed()

    try:
        actual = fingerprint_source(source)

    except (SourceChangedError, FileNotFoundError):
        return mark_changed()

    if expected is not None:
        if actual != expected:
            return mark_changed()
        return True

    if imported_bytes or imported_lines:
        raise RuntimeError(
            "Imported source has no fingerprint"
        )

    db.execute("""
        UPDATE source_files
        SET sha256 = ?,
            updated_at = CURRENT_TIMESTAMP
        WHERE id = ?
    """, (actual, source_id))

    return True
