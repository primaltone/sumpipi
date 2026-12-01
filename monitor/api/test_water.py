"""Historical water REST API regression tests."""

import unittest

from unittest.mock import patch

from monitor.api.app import create_app
from monitor.queries import test_water

from monitor.queries.database import (
    QueryTimeoutError,
    QueryDatabaseError,
)


class WaterAPITests(unittest.TestCase):

    def setUp(self):
        test_water.RawWaterTests.setUp(self)

        self.app = create_app({
            "TESTING": True,
            "HISTORICAL_DATABASE": self.path,
        })

        self.client = self.app.test_client()

    def get_water(self, **kwargs):
        parameters = {
            "start": "1970-01-01T00:01:40Z",
            "end": "1970-01-01T00:01:45Z",
            "resolution": "raw",
        }

        parameters.update(kwargs)

        return self.client.get(
            "/api/v1/water",
            query_string=parameters,
        )

    def test_raw_response(self):
        response = self.get_water()

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json["point_count"], 4)
        self.assertEqual(response.json["resolution"], "raw")
        self.assertEqual(response.json["unit"], "in")

    def test_aggregate_response(self):
        response = self.get_water(resolution="5s")

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json["point_count"], 1)

        bucket = response.json["points"][0]

        self.assertEqual(bucket["sample_count"], 6)
        self.assertEqual(bucket["max_in"], 18.5)
        self.assertAlmostEqual(bucket["average_in"], 10.165)

    def test_automatic_resolution(self):
        response = self.get_water(resolution="auto")

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json["resolution"], "1s")
        self.assertEqual(response.json["point_count"], 5)

    def test_suspect_filter(self):
        response = self.get_water(quality="suspect")

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json["point_count"], 2)

    def test_all_filter(self):
        response = self.get_water(quality="all")

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json["point_count"], 6)

    def test_invalid_range(self):
        response = self.get_water(
            end="1970-01-01T00:01:39Z"
        )

        self.assertEqual(response.status_code, 400)

    def test_invalid_quality(self):
        response = self.get_water(quality="unknown")

        self.assertEqual(response.status_code, 400)

    def test_result_limit(self):
        response = self.get_water(max_points=2)

        self.assertEqual(response.status_code, 422)
        self.assertEqual(
            response.json["error"]["code"],
            "result_limit",
        )

    def test_timeout(self):
        with patch(
            "monitor.api.routes.water.query_raw_water",
            side_effect=QueryTimeoutError(),
        ):
            response = self.get_water()

        self.assertEqual(response.status_code, 503)
        self.assertEqual(
            response.json["error"]["code"],
            "query_timeout",
        )

    def test_database_error_redaction(self):
        with patch(
            "monitor.api.routes.water.query_raw_water",
            side_effect=QueryDatabaseError(
                "/private/database/path"
            ),
        ):
            with self.assertLogs(
                self.app.logger, level="ERROR"
            ):
                response = self.get_water()

        self.assertEqual(response.status_code, 503)
        self.assertNotIn(
            b"/private/database/path",
            response.data,
        )

    def test_empty_range(self):
        response = self.get_water(
            start="1970-01-01T00:03:20Z",
            end="1970-01-01T00:03:25Z",
        )

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json["points"], [])

    def test_missing_buckets(self):
        response = self.get_water(
            start="1970-01-01T00:03:20Z",
            end="1970-01-01T00:03:25Z",
            resolution="5s",
        )

        self.assertEqual(response.status_code, 200)

        bucket = response.json["points"][0]

        self.assertEqual(bucket["coverage_status"], "missing")
        self.assertIsNone(bucket["average_in"])

    def test_cache_disabled(self):
        response = self.get_water()

        self.assertEqual(
            response.headers["Cache-Control"],
            "no-store",
        )


if __name__ == "__main__":
    unittest.main()
