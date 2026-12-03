"""Regression tests for the replacement feed and opt-in hourly history."""

import hashlib
from io import BytesIO
import sqlite3
import unittest
from datetime import UTC, datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from urllib.error import HTTPError

from monitor.api.app import create_app
from monitor.weather.ghcnh import (
    DATASET, REQUIRED, import_station_year, parse_routine, refresh_year, scheduled_years,
)
from monitor.weather.hourly_reader import query_hourly

WEATHER = Path(__file__).parent
STATION = "USW00093820"


def sample(stamp, amount="", code="", source="223", quality="1"):
    return {
        "STATION": STATION,
        "DATE": stamp,
        "temperature": "10.0",
        "temperature_Quality_Code": quality,
        "temperature_Report_Type": "FM15",
        "temperature_Source_Code": source,
        "precipitation": amount,
        "precipitation_Measurement_Code": code,
        "precipitation_Quality_Code": quality,
        "precipitation_Report_Type": "FM15",
        "precipitation_Source_Code": source,
    }


def epoch(date):
    return int(datetime.fromisoformat(date).replace(tzinfo=UTC).timestamp())


class GHCNhTests(unittest.TestCase):
    def setUp(self):
        scratch = TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)
        self.database = self.root / "weather.db"
        self.db = sqlite3.connect(self.database)
        self.addCleanup(self.db.close)
        for filename in ("schema.sql", "views.sql"):
            self.db.executescript((WEATHER / filename).read_text())
        with self.db:
            self.db.execute("""
                INSERT INTO weather_locations (provider, location_key, location_type)
                VALUES ('NOAA', 'USW00093820', 'station'),
                       ('NOAA', '72422093820', 'station')
            """)

    def load(self, year, *rows):
        columns = sorted(REQUIRED)
        source = "\n".join([
            "|".join(columns),
            *("|".join(row[column] for column in columns) for row in rows),
        ]) + "\n"
        digest = hashlib.sha256(source.encode()).hexdigest()
        path = self.root / "station.psv"
        path.write_text(source)
        return import_station_year(
            self.db, path, f"{DATASET}/{year}/{digest}.psv.gz", year, digest,
        )

    def points(self, start, end):
        return query_hourly(self.db, epoch(start), epoch(end))

    def test_missing_zero_trace_and_quality(self):
        self.load(2026,
            sample("2026-01-01T00:54:00"),
            sample("2026-01-01T01:54:00", "0"),
            sample("2026-01-01T02:54:00", "0", "T"),
            sample("2026-01-01T03:54:00", "5", quality="2"),
            sample("2026-01-01T04:54:00", "1.27", quality="", source="413"),
        )
        points = self.points("2026-01-01T00:00:00", "2026-01-01T06:00:00")
        self.assertEqual([p["precipitation_inches"] for p in points],
                         [None, 0, 0, None, .05, None])
        self.assertEqual([p["precipitation_trace"] for p in points],
                         [False, False, True, False, False, False])
        self.assertEqual(points[4]["temperature_f"], 50)
        self.assertIs(points[4]["temperature_quality_reported"], False)
        self.assertIs(points[4]["precipitation_quality_reported"], False)

    def test_gap_and_intermediate_report_are_not_hourly_totals(self):
        first = sample("2026-01-01T00:54:00")
        intermediate = sample("2026-01-01T01:30:00", "2")
        intermediate["temperature_Report_Type"] = "FM16"
        self.load(2026, first, intermediate, sample("2026-01-01T02:54:00", "10"))
        points = self.points("2026-01-01T01:00:00", "2026-01-01T03:00:00")
        self.assertEqual([p["precipitation_inches"] for p in points], [None, None])
        self.assertEqual(points[1]["temperature_f"], 50)

    def test_rollover_uses_previous_year_report(self):
        self.load(2025, sample("2025-12-31T23:54:00"))
        self.load(2026, sample("2026-01-01T00:54:00", "2.54"))
        point, = self.points("2026-01-01T00:00:00", "2026-01-01T01:00:00")
        self.assertEqual(point["precipitation_inches"], .1)

    def test_revision_replaces_active_rows_without_double_count(self):
        first = sample("2026-01-01T00:54:00")
        old = sample("2026-01-01T01:54:00", "2.54")
        new = sample("2026-01-01T01:54:00", "5.08")
        self.assertEqual(self.load(2026, first, old), 2)
        self.assertEqual(self.load(2026, first, old), 0)
        self.assertEqual(self.load(2026, first, new), 2)
        with self.assertRaises(ValueError):
            self.load(2026, first)
        with self.assertRaises(ValueError):
            self.load(2026, first, old)
        point, = self.points("2026-01-01T01:00:00", "2026-01-01T02:00:00")
        self.assertEqual(point["precipitation_inches"], .2)
        self.assertEqual(self.db.execute(
            "SELECT count(*) FROM hourly_observations"
        ).fetchone()[0], 2)

    def test_legacy_precipitation_wins_overlap(self):
        self.load(2025, sample("2025-08-25T01:54:00"),
                  sample("2025-08-25T02:54:00", "5.08"))
        with self.db:
            source = self.db.execute("""
                INSERT INTO weather_sources
                (location_id,dataset,relative_path,sha256,size_bytes,
                 imported_at_utc,parser_version)
                VALUES (2,'noaa-hourly','legacy.csv','x',1,'2025-08-25','1')
            """).lastrowid
            stamp = epoch("2025-08-25T02:54:00")
            report = self.db.execute("""
                INSERT INTO hourly_observations
                (source_id,source_row,observation_utc,observation_epoch,report_type)
                VALUES (?,1,?,?,'FM-15')
            """, (source,"2025-08-25T02:54:00Z",stamp)).lastrowid
            self.db.execute("""
                INSERT INTO precipitation_observations
                (observation_id,field_name,duration_hours,start_epoch,end_epoch,
                 amount_mm,condition_code,quality_code,is_trace,raw_value)
                VALUES (?,'AA1',1,?,?,2.54,'9','1',0,'')
            """, (report,stamp-3600,stamp))
        point, = self.points("2025-08-25T02:00:00", "2025-08-25T03:00:00")
        self.assertEqual(point["precipitation_inches"], .1)

    def test_api_preserves_daily_contract_and_rejects_unbounded_hourly(self):
        self.load(2026, sample("2026-01-01T00:54:00"),
                  sample("2026-01-01T01:54:00", "0"))
        client = create_app({
            "TESTING": True, "WEATHER_DATABASE": self.database,
        }).test_client()
        path = "/api/v1/weather/history"
        daily = client.get(path, query_string={"start": "2026-01-01", "end": "2026-01-02"})
        self.assertEqual(daily.status_code, 200)
        self.assertEqual(daily.json["resolution"], "1d")
        self.assertEqual(daily.json["missing_days"], 1)
        hours = {"start": "2026-01-01T00:00:00Z", "end": "2026-01-01T02:00:00Z",
                 "resolution": "1h", "max_points": 2}
        hourly = client.get(path, query_string=hours)
        self.assertEqual(hourly.status_code, 200)
        self.assertEqual(hourly.json["resolution"], "1h")
        self.assertEqual(hourly.json["points"][1]["precipitation_inches"], 0)
        for invalid in (dict(hours, max_points=1), dict(hours, quality="all")):
            self.assertEqual(client.get(path, query_string=invalid).status_code, 400)
        with self.db:
            self.db.execute("""
                INSERT INTO weather_locations (provider, location_key, location_type)
                VALUES ('NOAA', 'USW00099999', 'station')
            """)
        client.application.config["NOAA_DAILY_STATION"] = "USW00099999"
        self.assertEqual(client.get(path, query_string=hours).status_code, 503)

    def test_schedule_checks_previous_year_at_rollover(self):
        self.assertEqual(scheduled_years(datetime(2027, 1, 5, tzinfo=UTC)), [2026, 2027])
        self.assertEqual(scheduled_years(datetime(2027, 1, 31, tzinfo=UTC)), [2026, 2027])
        self.assertEqual(scheduled_years(datetime(2027, 2, 1, tzinfo=UTC)), [2027])

    def test_conditional_request_validator_must_match_active_revision(self):
        self.load(2026, sample("2026-01-01T00:54:00"))
        digest = self.db.execute("SELECT sha256 FROM weather_sources").fetchone()[0]
        directory = self.root / DATASET / "2026"
        directory.mkdir(parents=True)
        validator = directory / "etag"
        error = HTTPError("https://example.test", 304, "Not modified", None, None)
        validator.write_text(f"{digest}\nexample-etag\n")
        with patch("monitor.weather.ghcnh.urlopen", side_effect=error) as get:
            self.assertEqual(refresh_year(self.db, self.root, 2026), 0)
            request = get.call_args.args[0]
            self.assertEqual(request.get_header("If-none-match"), "example-etag")
        validator.write_text("different-digest\nother-etag\n")
        with patch("monitor.weather.ghcnh.urlopen", side_effect=error) as get:
            with self.assertRaises(HTTPError):
                refresh_year(self.db, self.root, 2026)
            self.assertIsNone(get.call_args.args[0].get_header("If-none-match"))

    def test_truncated_download_cannot_replace_active_revision(self):
        self.load(2026, sample("2026-01-01T00:54:00"))
        body = BytesIO(b"short response")
        body.status = 200
        body.headers = {"Content-Length": "256"}
        with patch("monitor.weather.ghcnh.urlopen", return_value=body):
            with self.assertRaisesRegex(ValueError, "truncated"):
                refresh_year(self.db, self.root, 2026)
        self.assertEqual(self.db.execute(
            "SELECT count(*) FROM hourly_observations"
        ).fetchone()[0], 1)
        self.assertFalse(list(self.root.glob(f"{DATASET}/2026/*.gz")))

    def test_unusable_precipitation_flags_and_wrong_station(self):
        for code in ("1", "I", "E", "4"):
            with self.subTest(code=code):
                _, precipitation = parse_routine(sample("2026-01-01T01:54:00", "2", code), 2026)
                self.assertIsNone(precipitation)
        with self.assertRaises(ValueError):
            parse_routine(dict(sample("2026-01-01T01:54:00"), STATION="wrong"), 2026)
