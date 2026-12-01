from datetime import date
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from monitor.db.discovery import discover_files


class DiscoveryTests(unittest.TestCase):

    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.root = Path(self.temp.name)
        self.today = date(2026, 12, 1)

    def create(self, relative, content=b"sample\n"):
        path = self.root / relative
        path.parent.mkdir(
            parents=True, exist_ok=True
        )
        path.write_bytes(content)
        return path

    def discover(self, **kwargs):
        return discover_files(
            self.root,
            today=self.today,
            **kwargs
        )

    def test_empty_directory(self):
        self.assertEqual(self.discover(), [])

    def test_water_file(self):
        self.create(
            "2017-12-18/sump_distance.txt"
        )
        files = self.discover()
        self.assertEqual(len(files), 1)
        self.assertEqual(
            files[0].sensor_type, "water"
        )

    def test_environment_file(self):
        self.create(
            "2017-12-18/temp_humidity.txt"
        )
        self.assertEqual(
            self.discover()[0].sensor_type,
            "environment"
        )

    def test_both_sensor_files(self):
        self.create(
            "2017-12-18/sump_distance.txt"
        )
        self.create(
            "2017-12-18/temp_humidity.txt"
        )
        self.assertEqual(len(self.discover()), 2)

    def test_relative_path(self):
        relative = "2017-12-18/sump_distance.txt"
        self.create(relative)
        self.assertEqual(
            self.discover()[0].relative_path,
            relative
        )

    def test_metadata(self):
        path = self.create(
            "2017-12-18/sump_distance.txt"
        )
        source = self.discover()[0]
        metadata = path.stat()

        self.assertEqual(
            source.size_bytes, metadata.st_size
        )
        self.assertEqual(
            source.mtime_ns, metadata.st_mtime_ns
        )
        self.assertEqual(
            source.inode, metadata.st_ino
        )
        self.assertEqual(
            source.device, metadata.st_dev
        )

    def test_empty_file_preserved(self):
        self.create(
            "2017-12-18/sump_distance.txt",
            b""
        )
        self.assertEqual(
            self.discover()[0].size_bytes, 0
        )

    def test_chronological_order(self):
        for day in (
            "2025-01-01",
            "2017-12-18",
            "2020-01-01",
        ):
            self.create(
                f"{day}/sump_distance.txt"
            )

        self.assertEqual(
            [s.log_date for s in self.discover()],
            [
                "2017-12-18",
                "2020-01-01",
                "2025-01-01",
            ]
        )

    def test_first_date(self):
        self.create(
            "2020-01-01/sump_distance.txt"
        )
        self.create(
            "2020-01-02/sump_distance.txt"
        )
        self.assertEqual(
            len(self.discover(
                first_date="2020-01-02"
            )),
            1
        )

    def test_last_date(self):
        self.create(
            "2020-01-01/sump_distance.txt"
        )
        self.create(
            "2020-01-02/sump_distance.txt"
        )
        self.assertEqual(
            len(self.discover(
                last_date="2020-01-01"
            )),
            1
        )

    def test_inclusive_date_range(self):
        self.create(
            "2020-01-01/sump_distance.txt"
        )
        self.assertEqual(
            len(self.discover(
                first_date="2020-01-01",
                last_date="2020-01-01"
            )),
            1
        )

    def test_invalid_date_range(self):
        with self.assertRaises(ValueError):
            self.discover(
                first_date="2020-01-02",
                last_date="2020-01-01"
            )

    def test_invalid_date(self):
        with self.assertRaises(ValueError):
            self.discover(first_date="invalid")

    def test_sensor_filter(self):
        self.create(
            "2020-01-01/sump_distance.txt"
        )
        self.create(
            "2020-01-01/temp_humidity.txt"
        )

        for kind in ("water", "environment"):
            files = self.discover(
                sensor_type=kind
            )
            self.assertEqual(len(files), 1)
            self.assertEqual(
                files[0].sensor_type, kind
            )

    def test_invalid_sensor_filter(self):
        with self.assertRaises(ValueError):
            self.discover(sensor_type="invalid")

    def test_ignore_summary_files(self):
        self.create("sump_daily.txt")
        self.create("temp_daily.txt")
        self.assertEqual(self.discover(), [])

    def test_ignore_diagnostics(self):
        self.create("monitor/sump_distance.txt")
        self.assertEqual(self.discover(), [])

    def test_ignore_invalid_calendar_date(self):
        self.create(
            "2020-02-30/sump_distance.txt"
        )
        self.assertEqual(self.discover(), [])

    def test_ignore_noncanonical_date(self):
        self.create(
            "20200101/sump_distance.txt"
        )
        self.assertEqual(self.discover(), [])

    def test_ignore_unknown_filename(self):
        self.create("2020-01-01/sedfwwutY")
        self.assertEqual(self.discover(), [])

    def test_ignore_nested_file(self):
        self.create(
            "2020-01-01/backup/sump_distance.txt"
        )
        self.assertEqual(self.discover(), [])

    def test_ignore_directory_named_as_file(self):
        path = (
            self.root
            / "2020-01-01/sump_distance.txt"
        )
        path.mkdir(parents=True)
        self.assertEqual(self.discover(), [])

    def test_ignore_file_symlink(self):
        target = self.create("target.txt")
        directory = self.root / "2020-01-01"
        directory.mkdir()

        (directory / "sump_distance.txt").symlink_to(
            target
        )

        self.assertEqual(self.discover(), [])

    def test_ignore_directory_symlink(self):
        self.create("backup/sump_distance.txt")

        (self.root / "2020-01-01").symlink_to(
            self.root / "backup",
            target_is_directory=True
        )

        self.assertEqual(self.discover(), [])

    def test_today_excluded_by_default(self):
        self.create(
            "2026-12-01/sump_distance.txt"
        )
        self.assertEqual(self.discover(), [])

    def test_today_explicitly_included(self):
        self.create(
            "2026-12-01/sump_distance.txt"
        )
        self.assertEqual(
            len(self.discover(include_today=True)),
            1
        )

    def test_future_file_excluded(self):
        self.create(
            "2026-12-02/sump_distance.txt"
        )
        self.assertEqual(
            self.discover(include_today=True),
            []
        )

    def test_missing_root(self):
        with self.assertRaises(FileNotFoundError):
            discover_files(
                self.root / "missing"
            )

    def test_root_is_file(self):
        path = self.create("file.txt")

        with self.assertRaises(NotADirectoryError):
            discover_files(path)


if __name__ == "__main__":
    unittest.main()
