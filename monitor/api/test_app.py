"""Regression tests for the SumpPi API foundation."""

import unittest

from pathlib import Path
from unittest.mock import patch

from monitor.api.app import create_app
from monitor.api.errors import APIError
from monitor.db.initialize import DEVELOPMENT_DATABASE


class APIFoundationTests(unittest.TestCase):

    def setUp(self):
        self.app = create_app({"TESTING": True})
        self.client = self.app.test_client()

    def test_api_index(self):
        response = self.client.get("/api/v1")

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json["name"], "SumpPi")
        self.assertEqual(response.json["api_version"], "v1")
        self.assertEqual(response.json["schema_version"], 1)

    def test_health(self):
        response = self.client.get("/api/v1/health")

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json["status"], "ok")
        self.assertEqual(
            response.json["scope"],
            "api_process",
        )

    def test_default_development_database(self):
        self.assertEqual(
            self.app.config["HISTORICAL_DATABASE"],
            DEVELOPMENT_DATABASE,
        )

    def test_configuration_override(self):
        path = Path("/nonexistent/test.db")

        app = create_app({
            "HISTORICAL_DATABASE": path,
        })

        self.assertEqual(
            app.config["HISTORICAL_DATABASE"],
            path,
        )

    def test_configuration_isolation(self):
        app = create_app({"MAX_POINTS": 123})

        self.assertEqual(app.config["MAX_POINTS"], 123)
        self.assertEqual(
            self.app.config["MAX_POINTS"],
            5000,
        )

    def test_missing_route(self):
        response = self.client.get("/api/v1/nonexistent")

        self.assertEqual(response.status_code, 404)
        self.assertEqual(
            response.json["error"]["code"],
            "not_found",
        )

    def test_method_not_allowed(self):
        response = self.client.post("/api/v1/health")

        self.assertEqual(response.status_code, 405)
        self.assertEqual(
            response.json["error"]["code"],
            "method_not_allowed",
        )
        self.assertIn("GET", response.headers["Allow"])

    def test_cache_control(self):
        response = self.client.get("/api/v1/health")

        self.assertEqual(
            response.headers["Cache-Control"],
            "no-store",
        )

    def test_content_type_protection(self):
        response = self.client.get("/api/v1/health")

        self.assertEqual(
            response.headers["X-Content-Type-Options"],
            "nosniff",
        )

    def test_api_error(self):

        @self.app.get("/test-error")
        def fail():
            raise APIError(
                "invalid_parameter",
                "Invalid parameter.",
                400,
            )

        response = self.client.get("/test-error")

        self.assertEqual(response.status_code, 400)
        self.assertEqual(
            response.json["error"]["code"],
            "invalid_parameter",
        )

    def test_internal_error_redaction(self):

        @self.app.get("/test-internal-error")
        def fail():
            raise RuntimeError("private/internal/path")

        with patch.object(self.app.logger, "exception"):
            response = self.client.get(
                "/test-internal-error"
            )

        self.assertEqual(response.status_code, 500)
        self.assertNotIn(
            b"private/internal/path",
            response.data,
        )

    def test_no_database_access(self):
        with patch(
            "sqlite3.connect",
            side_effect=AssertionError(
                "Unexpected database access"
            ),
        ):
            app = create_app({"TESTING": True})
            client = app.test_client()

            self.assertEqual(
                client.get("/api/v1").status_code,
                200,
            )
            self.assertEqual(
                client.get("/api/v1/health").status_code,
                200,
            )


if __name__ == "__main__":
    unittest.main()
