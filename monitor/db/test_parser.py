"""Historical parser regression tests."""

import unittest
from datetime import datetime, timedelta

from monitor.db.parser import (
    parse_record,
    parse_water,
    parse_environment,
    parse_timestamp,
    scaled_integer,
    ParseError,
    INT64_MAX,
    UINT64_MAX
)


def water(
    height="10.48",
    runtime="1180799.58",
    cycles="180312",
    timestamp="2026-11-30 21:52:08"
):
    return (
        f'{timestamp} water height: {height}" '
        f"sump run time: {runtime}s "
        f"sump cycles: {cycles}\n"
    ).encode("ascii")


def environment(
    temperature="62.78",
    humidity="21.2",
    timestamp="2026-11-30 21:52:08"
):
    return (
        f"{timestamp} temperature: {temperature}F "
        f"humidity: {humidity}%\n"
    ).encode("ascii")


class ParserTests(unittest.TestCase):

    def assert_parse_error(self, code, function, *args):
        with self.assertRaises(ParseError) as result:
            function(*args)

        self.assertEqual(result.exception.code, code)

    def test_historical_timestamp_equivalence(self):
        from monitor.db.parser import resolve_timestamp

        current = datetime(2017, 1, 1)
        end = datetime(2027, 1, 1)

        while current < end:
            raw = current.isoformat(sep=" ")

            self.assertEqual(
                parse_timestamp(raw),
                resolve_timestamp(raw),
                raw
            )

            current += timedelta(hours=1)

    def test_dst_minute_equivalence(self):
        from monitor.db.parser import resolve_timestamp

        for day in (
            "2020-03-08",
            "2020-11-01",
            "2026-03-08",
            "2026-11-01"
        ):
            start = datetime.fromisoformat(day)

            for minute in range(1440):
                raw = (
                    start + timedelta(minutes=minute)
                ).isoformat(sep=" ")

                self.assertEqual(
                    parse_timestamp(raw),
                    resolve_timestamp(raw),
                    raw
                )

    def test_outside_optimized_range(self):
        from monitor.db.parser import (
            resolve_timestamp,
            daily_offset
        )

        daily_offset.cache_clear()

        for raw in (
            "2016-06-01 12:00:00",
            "2027-06-01 12:00:00",
            "2030-11-03 01:30:00"
        ):
            self.assertEqual(
                parse_timestamp(raw),
                resolve_timestamp(raw)
            )

        self.assertEqual(
            daily_offset.cache_info().misses,
            0
        )

    def test_daily_cache_reuse(self):
        from monitor.db.parser import daily_offset

        daily_offset.cache_clear()

        for second in range(60):
            parse_timestamp(
                f"2026-11-30 12:00:{second:02d}"
            )

        info = daily_offset.cache_info()

        self.assertEqual(info.misses, 1)
        self.assertEqual(info.hits, 59)

    def test_explicit_utc_bypasses_cache(self):
        from monitor.db.parser import daily_offset

        daily_offset.cache_clear()

        parse_timestamp(
            "2017-12-19 00:00:00 UTC"
        )

        self.assertEqual(
            daily_offset.cache_info().misses,
            0
        )

    def test_transition_day_uses_full_resolution(self):
        from monitor.db.parser import daily_offset

        self.assertIsNone(
            daily_offset("2020-03-08")
        )

        self.assertIsNone(
            daily_offset("2020-11-01")
        )

    def test_standard_water(self):
        result = parse_water(water())

        self.assertEqual(
            result["water_height_centi_in"], 1048
        )

        self.assertEqual(
            result["runtime_ms"], 1180799580
        )

        self.assertEqual(
            result["cycle_count"], 180312
        )

    def test_early_water_format_without_quote(self):
        raw = (
            b"2017-12-19 01:12:25  water height: 5.95 "
            b"sump run time: 7.23s sump cycles: 2\n"
        )

        result = parse_water(raw)

        self.assertEqual(
            result["water_height_centi_in"], 595
        )

        self.assertEqual(result["runtime_ms"], 7230)
        self.assertEqual(result["cycle_count"], 2)

    def test_standard_environment(self):
        result = parse_environment(environment())

        self.assertEqual(
            result["temperature_centi_f"], 6278
        )

        self.assertEqual(
            result["humidity_centi_pct"], 2120
        )

    def test_multiple_spaces(self):
        raw = water().replace(
            b" water height:", b"  water height:"
        )

        self.assertEqual(
            parse_water(raw)["water_height_centi_in"],
            1048
        )

    def test_crlf(self):
        result = parse_water(
            water().replace(b"\n", b"\r\n")
        )

        self.assertEqual(result["cycle_count"], 180312)

    def test_no_newline(self):
        result = parse_water(water().rstrip(b"\n"))

        self.assertEqual(result["cycle_count"], 180312)

    def test_one_decimal(self):
        result = parse_environment(
            environment("62.7", "30.6")
        )

        self.assertEqual(
            result["temperature_centi_f"], 6270
        )

        self.assertEqual(
            result["humidity_centi_pct"], 3060
        )

    def test_integer_measurement(self):
        result = parse_water(water(height="10"))

        self.assertEqual(
            result["water_height_centi_in"], 1000
        )

    def test_exact_milliseconds(self):
        result = parse_water(water(runtime="6.843"))

        self.assertEqual(result["runtime_ms"], 6843)

    def test_exact_centiseconds(self):
        result = parse_water(water(runtime="6.84"))

        self.assertEqual(result["runtime_ms"], 6840)

    def test_extra_zero_precision(self):
        self.assertEqual(
            scaled_integer("10.4800", 2), 1048
        )

    def test_excess_height_precision(self):
        self.assert_parse_error(
            "precision",
            parse_water,
            water(height="10.481")
        )

    def test_excess_runtime_precision(self):
        self.assert_parse_error(
            "precision",
            parse_water,
            water(runtime="6.8431")
        )

    def test_suspect_height_preserved(self):
        result = parse_water(water(height="33.99"))

        self.assertEqual(
            result["water_height_centi_in"], 3399
        )

    def test_negative_height_preserved(self):
        result = parse_water(water(height="-0.25"))

        self.assertEqual(
            result["water_height_centi_in"], -25
        )

    def test_negative_temperature_preserved(self):
        result = parse_environment(
            environment(temperature="-5.2")
        )

        self.assertEqual(
            result["temperature_centi_f"], -520
        )

    def test_suspect_humidity_preserved(self):
        result = parse_environment(
            environment(humidity="101.5")
        )

        self.assertEqual(
            result["humidity_centi_pct"], 10150
        )

    def test_negative_runtime_rejected(self):
        self.assert_parse_error(
            "format",
            parse_water,
            water(runtime="-1")
        )

    def test_negative_cycles_rejected(self):
        self.assert_parse_error(
            "format",
            parse_water,
            water(cycles="-1")
        )

    def test_zero_counters(self):
        result = parse_water(
            water(runtime="0", cycles="0")
        )

        self.assertEqual(result["runtime_ms"], 0)
        self.assertEqual(result["cycle_count"], 0)

    def test_signed_counter_boundary(self):
        result = parse_water(
            water(cycles=str(INT64_MAX))
        )

        self.assertEqual(
            result["cycle_count"], INT64_MAX
        )

        self.assertIsNone(
            result["cycles_overflow_text"]
        )

    def test_unsigned_counter_boundary(self):
        result = parse_water(
            water(cycles=str(UINT64_MAX))
        )

        self.assertIsNone(result["cycle_count"])

        self.assertEqual(
            result["cycles_overflow_text"],
            str(UINT64_MAX)
        )

    def test_unsigned_runtime_boundary(self):
        result = parse_water(
            water(runtime="18446744073709551.615")
        )

        self.assertIsNone(result["runtime_ms"])

        self.assertEqual(
            result["runtime_overflow_text"],
            str(UINT64_MAX)
        )

    def test_counter_overflow_rejected(self):
        self.assert_parse_error(
            "numeric_range",
            parse_water,
            water(cycles=str(UINT64_MAX + 1))
        )

    def test_runtime_overflow_rejected(self):
        self.assert_parse_error(
            "numeric_range",
            parse_water,
            water(runtime="18446744073709551.616")
        )

    def test_measurement_overflow_rejected(self):
        self.assert_parse_error(
            "numeric_range",
            parse_water,
            water(height="99999999999999999999")
        )

    def test_normal_timestamp(self):
        result = parse_timestamp(
            "2026-11-30 21:52:08"
        )

        self.assertEqual(
            result["time_quality"], "resolved"
        )

        self.assertEqual(
            result["timestamp_utc"], 1796093528
        )

    def test_explicit_utc(self):
        result = parse_timestamp(
            "2017-12-19 00:00:00 UTC"
        )

        self.assertEqual(
            result["timestamp_local"],
            "2017-12-18 19:00:00"
        )

        self.assertEqual(
            result["time_quality"], "resolved"
        )

    def test_dst_ambiguous(self):
        result = parse_timestamp(
            "2020-11-01 01:30:00"
        )

        self.assertEqual(
            result["time_quality"], "ambiguous"
        )

        self.assertIsNone(result["timestamp_utc"])

    def test_dst_nonexistent(self):
        result = parse_timestamp(
            "2020-03-08 02:30:00"
        )

        self.assertEqual(
            result["time_quality"], "invalid"
        )

        self.assertIsNone(result["timestamp_utc"])

    def test_invalid_calendar_date(self):
        self.assert_parse_error(
            "timestamp",
            parse_water,
            water(timestamp="2019-02-30 12:00:00")
        )

    def test_concatenated_records(self):
        self.assert_parse_error(
            "format",
            parse_water,
            water().rstrip(b"\n") + water()
        )

    def test_non_ascii(self):
        self.assert_parse_error(
            "encoding",
            parse_water,
            b"invalid\xff"
        )

    def test_empty_record(self):
        self.assert_parse_error(
            "empty",
            parse_water,
            b" \r\n"
        )

    def test_oversized_record(self):
        self.assert_parse_error(
            "record_length",
            parse_water,
            b"x" * 4097
        )

    def test_trailing_garbage(self):
        self.assert_parse_error(
            "format",
            parse_water,
            water().rstrip(b"\n") + b" garbage"
        )

    def test_dispatch_water(self):
        self.assertEqual(
            parse_record(water(), "water"),
            parse_water(water())
        )

    def test_dispatch_environment(self):
        self.assertEqual(
            parse_record(
                environment(), "environment"
            ),
            parse_environment(environment())
        )

    def test_invalid_sensor_type(self):
        self.assert_parse_error(
            "sensor_type",
            parse_record,
            water(),
            "unknown"
        )

    def test_duplicate_timestamp_preserved(self):
        first = parse_water(water(height="7.37"))
        second = parse_water(water(height="7.53"))

        self.assertEqual(
            first["timestamp_local"],
            second["timestamp_local"]
        )

        self.assertNotEqual(
            first["water_height_centi_in"],
            second["water_height_centi_in"]
        )

    def test_counter_reset_preserved(self):
        first = parse_water(water(cycles="67307"))

        second = parse_water(
            water(cycles="0", runtime="0")
        )

        self.assertEqual(first["cycle_count"], 67307)
        self.assertEqual(second["cycle_count"], 0)

    def test_counter_restoration_preserved(self):
        records = [
            parse_water(water(cycles=value))
            for value in ("67131", "0", "67131")
        ]

        self.assertEqual(
            [r["cycle_count"] for r in records],
            [67131, 0, 67131]
        )


if __name__ == "__main__":
    unittest.main()
