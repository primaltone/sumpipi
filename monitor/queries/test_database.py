"""Bounded database query regression tests."""

import sqlite3
import time
import unittest

from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from monitor.queries.database import (
    query_connection,
    fetch_bounded,
    QueryTimeoutError,
    QueryLimitError,
    QueryDatabaseError,
)


class QueryDatabaseTests(unittest.TestCase):

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)

        self.path = Path(directory.name) / "test.db"

        db = sqlite3.connect(self.path)

        try:
            db.execute("""
                CREATE TABLE samples (
                    id INTEGER PRIMARY KEY,
                    value INTEGER NOT NULL
                )
            """)

            db.executemany(
                "INSERT INTO samples(value) VALUES (?)",
                [(10,), (20,), (30,)],
            )

            db.commit()

        finally:
            db.close()

        def connect(path, readonly=True):
            self.assertTrue(readonly)

            connection = sqlite3.connect(
                Path(path).as_uri() + "?mode=ro",
                uri=True,
            )

            connection.row_factory = sqlite3.Row
            connection.execute("PRAGMA query_only=ON")

            return connection

        patcher = patch(
            "monitor.queries.database.connect_database",
            side_effect=connect,
        )

        patcher.start()
        self.addCleanup(patcher.stop)

    def test_read_query(self):
        with query_connection(self.path) as db:
            rows = fetch_bounded(
                db,
                "SELECT value FROM samples ORDER BY id",
                max_rows=3,
            )

        self.assertEqual(
            [row["value"] for row in rows],
            [10, 20, 30],
        )

    def test_parameterized_query(self):
        with query_connection(self.path) as db:
            rows = fetch_bounded(
                db,
                "SELECT value FROM samples WHERE value > ?",
                (15,),
                max_rows=3,
            )

        self.assertEqual(
            [row["value"] for row in rows],
            [20, 30],
        )

    def test_result_limit(self):
        with query_connection(self.path) as db:
            with self.assertRaises(QueryLimitError):
                fetch_bounded(
                    db,
                    "SELECT * FROM samples",
                    max_rows=2,
                )

    def test_empty_result(self):
        with query_connection(self.path) as db:
            rows = fetch_bounded(
                db,
                "SELECT * FROM samples WHERE id = -1",
                max_rows=1,
            )

        self.assertEqual(rows, [])

    def test_readonly_enforced(self):
        with self.assertRaises(QueryDatabaseError):
            with query_connection(self.path) as db:
                db.execute(
                    "DELETE FROM samples"
                )

    def test_invalid_sql(self):
        with self.assertRaises(QueryDatabaseError):
            with query_connection(self.path) as db:
                db.execute(
                    "SELECT * FROM nonexistent"
                )

    def test_query_deadline(self):
        start = time.monotonic()

        with self.assertRaises(QueryTimeoutError):
            with query_connection(
                self.path,
                timeout_seconds=0.05,
            ) as db:
                db.execute("""
                    WITH RECURSIVE counter(x) AS (
                        VALUES(0)
                        UNION ALL
                        SELECT x + 1
                        FROM counter
                        WHERE x < 100000000
                    )
                    SELECT SUM(x) FROM counter
                """).fetchone()

        self.assertLess(
            time.monotonic() - start,
            2.0,
        )

    def test_invalid_timeout(self):
        for timeout in (
            0, -1, float("inf"), float("nan")
        ):
            with self.subTest(timeout=timeout):
                with self.assertRaises(ValueError):
                    with query_connection(
                        self.path,
                        timeout_seconds=timeout,
                    ):
                        pass

    def test_invalid_row_limit(self):
        with query_connection(self.path) as db:
            for limit in (0, -1, True, 1.5):
                with self.subTest(limit=limit):
                    with self.assertRaises(ValueError):
                        fetch_bounded(
                            db,
                            "SELECT * FROM samples",
                            max_rows=limit,
                        )

    def test_connection_closed(self):
        with query_connection(self.path) as db:
            db.execute("SELECT 1")

        with self.assertRaises(sqlite3.ProgrammingError):
            db.execute("SELECT 1")

    def test_connection_closed_after_failure(self):
        with self.assertRaises(QueryDatabaseError):
            with query_connection(self.path) as db:
                db.execute("INVALID SQL")

        with self.assertRaises(sqlite3.ProgrammingError):
            db.execute("SELECT 1")

    def test_deadline_after_query(self):
        with self.assertRaises(QueryTimeoutError):
            with query_connection(
                self.path,
                timeout_seconds=0.01,
            ):
                time.sleep(0.03)


if __name__ == "__main__":
    unittest.main()
