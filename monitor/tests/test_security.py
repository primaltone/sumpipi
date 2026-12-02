import json
import secrets
import sqlite3
import tempfile
import time
import unittest
from contextlib import closing

from pathlib import Path

from flask import Flask, jsonify

from werkzeug.security import generate_password_hash

from monitor.api import security


ORIGIN = "https://sumppi.example.test"
PASSWORD = "temporary-test-password"


class SecurityTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.password_hash = generate_password_hash(
            PASSWORD, method="scrypt"
        )

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)

        root = Path(self.directory.name)

        self.config = root / "owner-auth.json"
        self.database = root / "auth.db"

        self.config.write_text(json.dumps({
            "password_hash": self.password_hash,
            "secret_key": secrets.token_hex(32),
            "origin": ORIGIN,
        }))

        self.config.chmod(0o600)

        self.app = self.make_app()
        self.client = self.app.test_client()

    def make_app(self):
        app = Flask(__name__)
        app.config["TESTING"] = True

        security.install(
            app, self.config, self.database
        )

        @app.post("/api/v1/test-owner")
        @security.require_owner
        def protected():
            return jsonify({"status": "ok"})

        return app

    def get(self, path, base=ORIGIN):
        return self.client.get(
            path, base_url=base
        )

    def post(self, path, data=None,
             origin=ORIGIN, csrf=None,
             base=ORIGIN):

        headers = {}

        if origin is not None:
            headers["Origin"] = origin

        if csrf is not None:
            headers["X-CSRF-Token"] = csrf

        return self.client.post(
            path,
            base_url=base,
            json=data,
            headers=headers,
        )

    def login(self, password=PASSWORD):
        return self.post(
            "/api/v1/auth/login",
            {"password": password}
        )

    def token(self):
        response = self.login()
        self.assertEqual(response.status_code, 200)
        return response.get_json()["csrf_token"]

    def test_guest_default(self):
        result = self.get(
            "/api/v1/auth/status"
        ).get_json()

        self.assertEqual(result["role"], "guest")
        self.assertIsNone(result["csrf_token"])

    def test_missing_configuration(self):
        self.config.unlink()

        app = self.make_app()
        client = app.test_client()

        result = client.get(
            "/api/v1/auth/status",
            base_url=ORIGIN,
        ).get_json()

        self.assertFalse(result["login_available"])
        self.assertEqual(result["role"], "guest")

    def test_insecure_config_permissions(self):
        self.config.chmod(0o644)

        app = self.make_app()

        self.assertFalse(
            app.config["OWNER_AUTH_ENABLED"]
        )

    def test_http_login_rejected(self):
        response = self.post(
            "/api/v1/auth/login",
            {"password": PASSWORD},
            base="http://sumppi.example.test",
        )

        self.assertEqual(response.status_code, 403)

    def test_wrong_host_rejected(self):
        response = self.post(
            "/api/v1/auth/login",
            {"password": PASSWORD},
            base="https://guest.example.test",
        )

        self.assertEqual(response.status_code, 403)

    def test_wrong_origin_rejected(self):
        response = self.post(
            "/api/v1/auth/login",
            {"password": PASSWORD},
            origin="https://other.example.test",
        )

        self.assertEqual(response.status_code, 403)

    def test_missing_origin_rejected(self):
        response = self.post(
            "/api/v1/auth/login",
            {"password": PASSWORD},
            origin=None,
        )

        self.assertEqual(response.status_code, 403)

    def test_successful_login(self):
        response = self.login()

        self.assertEqual(response.status_code, 200)

        cookie = response.headers["Set-Cookie"]

        for attribute in (
            "Secure", "HttpOnly", "SameSite=Strict"
        ):
            self.assertIn(attribute, cookie)

        result = self.get(
            "/api/v1/auth/status"
        ).get_json()

        self.assertEqual(result["role"], "owner")
        self.assertTrue(result["csrf_token"])

    def test_wrong_password(self):
        self.assertEqual(
            self.login("incorrect").status_code,
            401
        )

    def test_rate_limit(self):
        for _ in range(security.MAX_FAILED_LOGINS):
            self.assertEqual(
                self.login("incorrect").status_code,
                401
            )

        self.assertEqual(
            self.login().status_code, 429
        )

        # Verify that expired failures are removed.
        with closing(sqlite3.connect(self.database)) as db, db:
            db.execute("""
                UPDATE login_failures
                SET attempted_at=?
            """, (time.time() - 901,))

        self.assertEqual(
            self.login().status_code, 200
        )

    def test_guest_cannot_mutate(self):
        response = self.post(
            "/api/v1/test-owner"
        )

        self.assertEqual(response.status_code, 401)

    def test_missing_csrf_rejected(self):
        self.token()

        response = self.post(
            "/api/v1/test-owner"
        )

        self.assertEqual(response.status_code, 403)

    def test_wrong_csrf_rejected(self):
        self.token()

        response = self.post(
            "/api/v1/test-owner",
            csrf="incorrect",
        )

        self.assertEqual(response.status_code, 403)

    def test_owner_wrong_origin_rejected(self):
        token = self.token()

        response = self.post(
            "/api/v1/test-owner",
            csrf=token,
            origin="https://other.example.test",
        )

        self.assertEqual(response.status_code, 403)

    def test_authorized_owner(self):
        token = self.token()

        response = self.post(
            "/api/v1/test-owner",
            csrf=token,
        )

        self.assertEqual(response.status_code, 200)

    def test_logout(self):
        token = self.token()

        response = self.post(
            "/api/v1/auth/logout",
            csrf=token,
        )

        self.assertEqual(response.status_code, 200)

        response = self.post(
            "/api/v1/test-owner",
            csrf=token,
        )

        self.assertEqual(response.status_code, 401)

    def test_expired_session(self):
        token = self.token()

        with self.client.session_transaction(
            base_url=ORIGIN + "/api/v1/"
        ) as state:
            state["owner_expires"] = time.time() - 1

        response = self.post(
            "/api/v1/test-owner",
            csrf=token,
        )

        self.assertEqual(response.status_code, 401)

    def test_auth_responses_not_cached(self):
        response = self.get(
            "/api/v1/auth/status"
        )

        self.assertEqual(
            response.headers["Cache-Control"],
            "no-store"
        )


if __name__ == "__main__":
    unittest.main()
