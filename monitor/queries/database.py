"""Bounded read-only historical database queries."""

import math
import sqlite3
import time

from contextlib import contextmanager

from monitor.db.initialize import connect_database


class QueryError(RuntimeError):
    pass


class QueryTimeoutError(QueryError):
    pass


class QueryLimitError(QueryError):
    pass


class QueryDatabaseError(QueryError):
    pass


@contextmanager
def query_connection(
    database,
    timeout_seconds=5.0,
):
    if (
        not math.isfinite(timeout_seconds)
        or timeout_seconds <= 0
    ):
        raise ValueError(
            "Query timeout must be positive and finite."
        )

    deadline = time.monotonic() + timeout_seconds
    expired = False
    db = None

    def progress():
        nonlocal expired

        if time.monotonic() >= deadline:
            expired = True
            return 1

        return 0

    try:
        db = connect_database(
            database,
            readonly=True,
        )

        remaining = deadline - time.monotonic()

        if remaining <= 0:
            raise QueryTimeoutError(
                "Historical query deadline exceeded."
            )

        busy_ms = min(
            1000,
            max(0, int(remaining * 1000)),
        )

        db.execute(
            f"PRAGMA busy_timeout = {busy_ms}"
        )

        db.set_progress_handler(progress, 1000)

        yield db

        if time.monotonic() >= deadline:
            raise QueryTimeoutError(
                "Historical query deadline exceeded."
            )

    except sqlite3.Error as exc:
        if expired or time.monotonic() >= deadline:
            raise QueryTimeoutError(
                "Historical query deadline exceeded."
            ) from None

        raise QueryDatabaseError(
            "Historical database query failed."
        ) from exc

    finally:
        if db is not None:
            db.set_progress_handler(None, 0)
            db.close()


def fetch_bounded(
    db,
    sql,
    parameters=(),
    *,
    max_rows,
):
    if (
        not isinstance(max_rows, int)
        or isinstance(max_rows, bool)
        or max_rows < 1
    ):
        raise ValueError(
            "Maximum rows must be a positive integer."
        )

    cursor = db.execute(sql, parameters)

    try:
        rows = cursor.fetchmany(max_rows + 1)

        if len(rows) > max_rows:
            raise QueryLimitError(
                "Query exceeds maximum result size."
            )

        return rows

    finally:
        cursor.close()
