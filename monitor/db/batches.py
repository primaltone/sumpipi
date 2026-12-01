"""Transactional insertion of historical sensor records."""

from dataclasses import dataclass

from monitor.db.parser import parse_record, ParseError


DEFAULT_BATCH_SIZE = 5000


class CheckpointError(RuntimeError):
    """Import checkpoint does not match expected state."""


@dataclass(frozen=True, slots=True)
class Checkpoint:
    source_id: int
    sensor_type: str
    size_bytes: int
    imported_bytes: int
    imported_lines: int
    valid_records: int
    invalid_records: int
    status: str
    sha256: str | None


@dataclass(frozen=True, slots=True)
class BatchResult:
    records: int
    valid_records: int
    invalid_records: int
    bytes_processed: int
    complete: bool


def get_checkpoint(db, source_id):

    row = db.execute("""
        SELECT id, sensor_type, size_bytes,
               imported_bytes, imported_lines,
               valid_records, invalid_records,
               import_status, sha256
        FROM source_files
        WHERE id = ?
    """, (source_id,)).fetchone()

    if row is None:
        raise KeyError(source_id)

    checkpoint = Checkpoint(*row)

    if (
        checkpoint.imported_lines
        != checkpoint.valid_records
        + checkpoint.invalid_records
    ):
        raise CheckpointError(
            "Inconsistent checkpoint record counts"
        )

    return checkpoint


def insert_batch(db, checkpoint, records):
    """Insert one batch and its checkpoint atomically.

    records contains complete physical log lines as bytes.

    The caller must not have an active transaction.
    Source identity must already have been verified.
    """

    if db.in_transaction:
        raise CheckpointError(
            "Unexpected active transaction"
        )

    if checkpoint.status not in (
        "pending", "partial"
    ):
        raise CheckpointError(
            f"Source status: {checkpoint.status}"
        )

    if not checkpoint.sha256:
        raise CheckpointError(
            "Source fingerprint required"
        )

    offset = checkpoint.imported_bytes
    line = checkpoint.imported_lines

    water = []
    environment = []
    errors = []

    record_count = 0

    for raw in records:

        if not isinstance(raw, bytes):
            raise TypeError(
                "Physical record must be bytes"
            )

        if not raw:
            raise ValueError(
                "Empty physical record"
            )

        if b"\n" in raw[:-1]:
            raise ValueError(
                "Multiple physical lines in one record"
            )

        end = offset + len(raw)

        if end > checkpoint.size_bytes:
            raise CheckpointError(
                "Batch exceeds registered file size"
            )

        if (
            not raw.endswith(b"\n")
            and end != checkpoint.size_bytes
        ):
            raise CheckpointError(
                "Incomplete physical record"
            )

        line += 1
        record_count += 1

        identity = (
            checkpoint.source_id,
            offset,
            line
        )

        try:
            record = parse_record(
                raw,
                checkpoint.sensor_type
            )

        except ParseError as exc:

            errors.append(
                identity + (
                    exc.code,
                    exc.detail,
                    raw
                )
            )

        else:

            common = identity + (
                record["timestamp_raw"],
                record["timestamp_local"],
                record["timestamp_utc"],
                record["time_quality"]
            )

            if checkpoint.sensor_type == "water":

                water.append(
                    common + (
                        record["water_height_centi_in"],
                        record["runtime_ms"],
                        record["runtime_overflow_text"],
                        record["cycle_count"],
                        record["cycles_overflow_text"]
                    )
                )

            elif checkpoint.sensor_type == "environment":

                environment.append(
                    common + (
                        record["temperature_centi_f"],
                        record["humidity_centi_pct"]
                    )
                )

            else:
                raise ValueError(
                    "Unsupported sensor type"
                )

        offset = end

    valid = len(water) + len(environment)
    invalid = len(errors)

    complete = offset == checkpoint.size_bytes

    if not record_count and not complete:
        raise CheckpointError(
            "Empty batch before end of file"
        )

    status = "complete" if complete else "partial"

    try:

        db.execute("BEGIN IMMEDIATE")

        if get_checkpoint(
            db, checkpoint.source_id
        ) != checkpoint:

            raise CheckpointError(
                "Checkpoint changed before insertion"
            )

        db.executemany("""
            INSERT INTO water_samples (
                source_file_id,
                source_offset,
                source_line,
                timestamp_raw,
                timestamp_local,
                timestamp_utc,
                time_quality,
                water_height_centi_in,
                runtime_ms,
                runtime_overflow_text,
                cycle_count,
                cycles_overflow_text
            ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
        """, water)

        db.executemany("""
            INSERT INTO environment_samples (
                source_file_id,
                source_offset,
                source_line,
                timestamp_raw,
                timestamp_local,
                timestamp_utc,
                time_quality,
                temperature_centi_f,
                humidity_centi_pct
            ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
        """, environment)

        db.executemany("""
            INSERT INTO import_errors (
                source_file_id,
                source_offset,
                source_line,
                error_type,
                error_detail,
                raw_record
            ) VALUES (?, ?, ?, ?, ?, ?)
        """, errors)

        cursor = db.execute("""
            UPDATE source_files
            SET imported_bytes = ?,
                imported_lines = ?,
                valid_records = ?,
                invalid_records = ?,
                import_status = ?,
                updated_at = CURRENT_TIMESTAMP
            WHERE id = ?
        """, (
            offset,
            line,
            checkpoint.valid_records + valid,
            checkpoint.invalid_records + invalid,
            status,
            checkpoint.source_id
        ))

        if cursor.rowcount != 1:
            raise CheckpointError(
                "Checkpoint update failed"
            )

        db.commit()

    except BaseException:

        if db.in_transaction:
            db.rollback()

        raise

    return BatchResult(
        records=record_count,
        valid_records=valid,
        invalid_records=invalid,
        bytes_processed=(
            offset - checkpoint.imported_bytes
        ),
        complete=complete
    )
