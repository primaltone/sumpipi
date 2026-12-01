"""Resumable import of closed historical sensor files."""

from dataclasses import dataclass
import hashlib
import io
import os

from monitor.db.batches import (
    DEFAULT_BATCH_SIZE,
    CheckpointError,
    get_checkpoint,
    insert_batch,
)

from monitor.db.sources import (
    SourceChangedError,
    metadata_matches,
    register_source,
)


MAX_SOURCE_BYTES = 16 * 1024 * 1024


@dataclass(frozen=True, slots=True)
class ImportResult:
    source_id: int
    status: str
    batches: int
    records: int
    valid_records: int
    invalid_records: int
    bytes_processed: int


def read_snapshot(source):
    """Read a bounded, verified source snapshot."""

    if source.size_bytes > MAX_SOURCE_BYTES:
        raise ValueError(
            "Source exceeds historical import size limit"
        )

    flags = (
        os.O_RDONLY
        | os.O_NOFOLLOW
        | os.O_NONBLOCK
    )

    fd = os.open(source.path, flags)

    with os.fdopen(fd, "rb") as stream:

        if not metadata_matches(
            source, os.fstat(stream.fileno())
        ):
            raise SourceChangedError(
                "Source changed before reading"
            )

        data = stream.read(source.size_bytes + 1)

        if len(data) != source.size_bytes:
            raise SourceChangedError(
                "Source size changed during reading"
            )

        if not metadata_matches(
            source, os.fstat(stream.fileno())
        ):
            raise SourceChangedError(
                "Source changed during reading"
            )

        if not metadata_matches(
            source, source.path.lstat()
        ):
            raise SourceChangedError(
                "Source path replaced during reading"
            )

    return data, hashlib.sha256(data).hexdigest()


def mark_changed(db, source_id):

    with db:
        db.execute("""
            UPDATE source_files
            SET import_status = 'changed',
                updated_at = CURRENT_TIMESTAMP
            WHERE id = ?
        """, (source_id,))


def prepare_source(db, source):
    """Register and verify the exact bytes to import."""

    with db:
        registration = register_source(db, source)

    source_id = registration.source_id

    if registration.status == "changed":
        raise SourceChangedError(
            source.relative_path
        )

    if registration.status == "error":
        raise CheckpointError(
            "Source requires error review"
        )

    try:
        data, digest = read_snapshot(source)

    except (SourceChangedError, FileNotFoundError):

        mark_changed(db, source_id)
        raise

    try:

        db.execute("BEGIN IMMEDIATE")

        checkpoint = get_checkpoint(
            db, source_id
        )

        changed = (
            checkpoint.status == "changed"
            or checkpoint.size_bytes != len(data)
            or (
                checkpoint.sha256 is not None
                and checkpoint.sha256 != digest
            )
        )

        if changed:

            db.execute("""
                UPDATE source_files
                SET import_status = 'changed',
                    updated_at = CURRENT_TIMESTAMP
                WHERE id = ?
            """, (source_id,))

            db.commit()

            raise SourceChangedError(
                "Source fingerprint mismatch"
            )

        if checkpoint.sha256 is None:

            if (
                checkpoint.imported_bytes
                or checkpoint.imported_lines
                or checkpoint.status == "complete"
            ):
                raise CheckpointError(
                    "Existing import has no fingerprint"
                )

            db.execute("""
                UPDATE source_files
                SET sha256 = ?,
                    updated_at = CURRENT_TIMESTAMP
                WHERE id = ?
            """, (digest, source_id))

        db.commit()

    except BaseException:

        if db.in_transaction:
            db.rollback()

        raise

    return source_id, data


def import_source(
    db,
    source,
    *,
    batch_size=DEFAULT_BATCH_SIZE,
    max_batches=None,
    should_stop=None,
    on_batch=None,
):
    """Import or resume one closed historical file.

    Stop requests are honored between transactions.
    An interrupted batch is rolled back by insert_batch.
    """

    if db.in_transaction:
        raise CheckpointError(
            "Unexpected active transaction"
        )

    if (
        type(batch_size) is not int
        or not 1 <= batch_size <= 50000
    ):
        raise ValueError("Invalid batch size")

    if max_batches is not None:

        if (
            type(max_batches) is not int
            or max_batches < 0
        ):
            raise ValueError("Invalid batch limit")

    if should_stop is None:
        should_stop = lambda: False

    source_id, data = prepare_source(
        db, source
    )

    checkpoint = get_checkpoint(
        db, source_id
    )

    initial = checkpoint
    batches = 0

    if checkpoint.status not in (
        "pending", "partial", "complete"
    ):
        raise CheckpointError(
            f"Unexpected status: {checkpoint.status}"
        )

    offset = checkpoint.imported_bytes

    if not 0 <= offset <= len(data):
        raise CheckpointError(
            "Checkpoint outside source"
        )

    if (
        0 < offset < len(data)
        and data[offset - 1] != 10
    ):
        raise CheckpointError(
            "Checkpoint is not at a line boundary"
        )

    if (
        checkpoint.status == "complete"
        and offset != len(data)
    ):
        raise CheckpointError(
            "Complete source has incomplete checkpoint"
        )

    with io.BytesIO(data) as stream:

        stream.seek(offset)

        while checkpoint.status != "complete":

            if should_stop():
                break

            if (
                max_batches is not None
                and batches >= max_batches
            ):
                break

            records = []

            for _ in range(batch_size):

                raw = stream.readline()

                if not raw:
                    break

                records.append(raw)

            result = insert_batch(
                db, checkpoint, records
            )

            batches += 1

            checkpoint = get_checkpoint(
                db, source_id
            )

            if (
                checkpoint.imported_bytes
                != stream.tell()
            ):
                raise CheckpointError(
                    "Stream and checkpoint disagree"
                )

            if on_batch is not None:
                on_batch(result, checkpoint)

    return ImportResult(
        source_id=source_id,
        status=checkpoint.status,
        batches=batches,
        records=(
            checkpoint.imported_lines
            - initial.imported_lines
        ),
        valid_records=(
            checkpoint.valid_records
            - initial.valid_records
        ),
        invalid_records=(
            checkpoint.invalid_records
            - initial.invalid_records
        ),
        bytes_processed=(
            checkpoint.imported_bytes
            - initial.imported_bytes
        ),
    )
