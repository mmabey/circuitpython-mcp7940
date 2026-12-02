"""Host-side tests for the MCP7940M/MCP7940N driver, against the fake in conftest.py."""

import time
from typing import TYPE_CHECKING, cast

import pytest
from conftest import FakeMCP7940

import mcp7940
from mcp7940 import (
    MCP7940M,
    MCP7940N,
    AlarmMatch,
    MFPMode,
    SquareWave,
    calibration_from_drift,
    calibration_from_frequency,
)

if TYPE_CHECKING:
    from busio import I2C


def _t(  # noqa: PLR0917 - mirrors struct_time's positional fields
    year: int = 2026,
    month: int = 12,
    mday: int = 1,
    hour: int = 13,
    minute: int = 45,
    second: int = 30,
    wday: int = 1,
) -> time.struct_time:
    return time.struct_time((year, month, mday, hour, minute, second, wday, -1, -1))


@pytest.fixture(autouse=True)
def _no_sleep(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(mcp7940.time, "sleep", lambda _seconds: None)


# -- helpers --


@pytest.mark.parametrize("value", [0, 9, 10, 45, 59, 99])
def test_bcd_round_trip(value: int) -> None:
    assert mcp7940._bcd2bin(mcp7940._bin2bcd(value)) == value


@pytest.mark.parametrize("hour", range(24))
@pytest.mark.parametrize("twelve_hour", [False, True])
def test_hour_round_trip(hour: int, *, twelve_hour: bool) -> None:
    assert mcp7940._decode_hour(mcp7940._encode_hour(hour, twelve_hour=twelve_hour)) == hour


@pytest.mark.parametrize(
    ("hour", "register"),
    [(0, 0x52), (11, 0x51), (12, 0x72), (13, 0x61), (23, 0x71)],
)
def test_twelve_hour_encoding(hour: int, register: int) -> None:
    # 0x40 = 12-hour mode, 0x20 = PM; midnight is 12 AM, noon is 12 PM.
    assert mcp7940._encode_hour(hour, twelve_hour=True) == register


# -- construction --


def test_construction_writes_nothing(fake_n: FakeMCP7940) -> None:
    MCP7940N(cast("I2C", fake_n))
    assert fake_n.writes() == []


def test_construction_without_device_raises() -> None:
    with pytest.raises(ValueError, match="0x6F"):
        MCP7940M(cast("I2C", FakeMCP7940(present=False)))


def test_constructor_respects_address() -> None:
    with pytest.raises(ValueError, match="0x50"):
        MCP7940M(cast("I2C", FakeMCP7940()), address=0x50)


# -- timekeeping --


def test_power_on_state(rtc_m: MCP7940M) -> None:
    now = rtc_m.datetime
    assert (now.tm_year, now.tm_mon, now.tm_mday, now.tm_hour, now.tm_min, now.tm_sec) == (2001, 1, 1, 0, 0, 0)
    assert now.tm_wday == 0
    assert now.tm_yday == 1
    assert rtc_m.lost_power
    assert not rtc_m.oscillator_enabled
    assert not rtc_m.oscillator_running


def test_set_datetime_round_trip(rtc_m: MCP7940M) -> None:
    rtc_m.datetime = _t()
    now = rtc_m.datetime
    assert tuple(now)[:7] == (2026, 12, 1, 13, 45, 30, 1)
    assert now.tm_yday == 335
    assert not rtc_m.lost_power
    assert rtc_m.oscillator_enabled
    assert rtc_m.oscillator_running


def test_set_datetime_follows_datasheet_procedure(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.datetime = _t()  # starts the oscillator
    fake_n.transactions.clear()
    rtc_n.datetime = _t(hour=8)
    writes = fake_n.writes()
    # 1. clear ST, 2. load all seven registers with ST still clear, 3. set ST.
    assert writes[0] == (0x00, bytes((0x30,)))
    assert writes[1][0] == 0x00
    assert writes[1][1][0] & 0x80 == 0
    assert len(writes[1][1]) == 7
    assert writes[2] == (0x00, bytes((0x30 | 0x80,)))
    # OSCRUN was checked (read of RTCWKDAY) between stopping and loading.
    kinds = [(kind, register) for kind, register, _ in fake_n.transactions]
    stop = kinds.index(("write", 0x00))
    load = kinds.index(("write", 0x00), stop + 1)
    assert ("read", 0x03) in kinds[stop:load]


def test_set_datetime_waits_for_oscrun(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.datetime = _t()
    fake_n.oscrun_lag = 5
    rtc_n.datetime = _t(minute=0)
    assert rtc_n.datetime.tm_min == 0


def test_set_datetime_stuck_oscillator_raises(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.datetime = _t()
    fake_n.oscrun_stuck = True
    with pytest.raises(RuntimeError, match="OSCRUN"):
        rtc_n.datetime = _t(minute=0)


def test_set_datetime_writes_24_hour_format(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    fake_n.registers[0x02] = 0x40 | 0x20 | 0x01  # 1 PM in 12-hour mode
    rtc_n.datetime = _t(hour=22)
    assert fake_n.registers[0x02] == 0x22


def test_datetime_decodes_twelve_hour_registers(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    fake_n.registers[0x02] = 0x40 | 0x20 | 0x12  # 12 PM
    assert rtc_n.datetime.tm_hour == 12
    fake_n.registers[0x02] = 0x40 | 0x12  # 12 AM
    assert rtc_n.datetime.tm_hour == 0


def test_set_datetime_external_clock_mode(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.external_clock_input = True
    rtc_n.datetime = _t()
    assert rtc_n.external_clock_input
    assert not rtc_n.oscillator_enabled  # ST left alone in external-clock mode
    assert not rtc_n.lost_power
    assert fake_n.registers[0x07] & 0x08


def test_set_datetime_preserves_vbaten_and_clears_pwrfail(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.battery_backup_enabled = True
    fake_n.set_flag(0x03, 0x10)
    fake_n.registers[0x18] = 0x15
    rtc_n.datetime = _t()
    assert rtc_n.battery_backup_enabled
    assert not rtc_n.power_failed
    assert fake_n.registers[0x18] == 0


@pytest.mark.parametrize(
    "value",
    [
        _t(year=1999),
        _t(year=2100),
        _t(month=0),
        _t(month=13),
        _t(month=2, mday=29, year=2026),
        _t(month=4, mday=31),
        _t(mday=0),
        _t(hour=24),
        _t(minute=60),
        _t(second=60),
        _t(wday=7),
    ],
)
def test_set_datetime_rejects_invalid(rtc_m: MCP7940M, value: time.struct_time) -> None:
    with pytest.raises(ValueError, match="must be in"):
        rtc_m.datetime = value


def test_set_datetime_accepts_leap_day(rtc_m: MCP7940M) -> None:
    rtc_m.datetime = _t(year=2028, month=2, mday=29)
    assert rtc_m.datetime.tm_mday == 29
    assert rtc_m.datetime.tm_yday == 60


def test_clock_ticks_across_year(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.datetime = _t(year=2026, month=12, mday=31, hour=23, minute=59, second=59, wday=3)
    fake_m.tick()
    now = rtc_m.datetime
    assert tuple(now)[:7] == (2027, 1, 1, 0, 0, 0, 4)


def test_oscillator_enable_disable(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.oscillator_enabled = True
    assert rtc_m.oscillator_enabled
    assert not rtc_m.lost_power
    rtc_m.oscillator_enabled = False
    assert not rtc_m.oscillator_enabled
    assert not rtc_m.oscillator_running
    fake_m.transactions.clear()
    rtc_m.oscillator_enabled = False  # already off: no write
    assert fake_m.writes() == []


def test_oscillator_disable_waits_out_seconds_59(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.datetime = _t(minute=10, second=59)
    reads = {"n": 0}

    def tick_after_a_few_reads(_register: int) -> None:
        reads["n"] += 1
        if reads["n"] == 3:
            fake_m.tick()

    fake_m.before_read.append(tick_after_a_few_reads)
    rtc_m.oscillator_enabled = False
    now = rtc_m.datetime
    # The minute carried exactly once and the stale :59 was never written back.
    assert (now.tm_min, now.tm_sec) == (11, 0)


def test_is_leap_year_reads_lpyr(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    assert not rtc_m.is_leap_year
    fake_m.set_flag(0x05, 0x20)
    assert rtc_m.is_leap_year


def test_works_as_time_source_shape(rtc_m: MCP7940M) -> None:
    # rtc.set_time_source() only needs a `datetime` property returning struct_time.
    rtc_m.datetime = _t()
    assert isinstance(rtc_m.datetime, time.struct_time)


# -- alarms --


@pytest.mark.parametrize("match", [0, 1, 2, 3, 4, 7])
def test_alarm_round_trip(rtc_m: MCP7940M, match: int) -> None:
    rtc_m.alarm0 = (_t(month=7, mday=4, hour=9, minute=30, second=15, wday=5), match)
    alarm_time, got_match = rtc_m.alarm0
    assert got_match == match
    assert (alarm_time.tm_mon, alarm_time.tm_mday, alarm_time.tm_hour) == (7, 4, 9)
    assert (alarm_time.tm_min, alarm_time.tm_sec, alarm_time.tm_wday) == (30, 15, 5)


def test_alarm_registers(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.alarm1 = (_t(month=12, mday=25, hour=7, minute=0, second=0, wday=3), AlarmMatch.ALL)
    assert bytes(fake_m.registers[0x11:0x17]) == bytes((0x00, 0x00, 0x07, 0x70 | 0x04, 0x25, 0x12))


def test_alarm_set_in_one_transaction(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.alarm0 = (_t(), AlarmMatch.MINUTES)
    writes = fake_m.writes()
    assert len(writes) == 1
    assert writes[0][0] == 0x0A
    assert len(writes[0][1]) == 6


def test_alarm_set_clears_flag_and_keeps_polarity(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.alarm_polarity = True
    fake_m.set_flag(0x0D, 0x08)
    assert rtc_m.alarm0_status
    rtc_m.alarm0 = (_t(), AlarmMatch.SECONDS)
    assert not rtc_m.alarm0_status
    assert rtc_m.alarm_polarity


def test_alarm_hours_follow_twelve_hour_mode(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    fake_m.registers[0x02] = 0x40 | 0x09  # RTCHOUR in 12-hour mode
    rtc_m.alarm0 = (_t(hour=15), AlarmMatch.HOURS)
    assert fake_m.registers[0x0C] == 0x20 | 0x03  # 3 PM (12/24 bit is the read-only mirror)
    assert rtc_m.alarm0[0].tm_hour == 15


def test_alarm_accepts_feb_29(rtc_m: MCP7940M) -> None:
    rtc_m.alarm0 = (_t(year=2027, month=2, mday=29), AlarmMatch.DATE)
    assert rtc_m.alarm0[0].tm_mday == 29


@pytest.mark.parametrize("match", [5, 6, 8, -1])
def test_alarm_rejects_reserved_match(rtc_m: MCP7940M, match: int) -> None:
    with pytest.raises(ValueError, match="AlarmMatch"):
        rtc_m.alarm0 = (_t(), match)


def test_alarm_rejects_invalid_time(rtc_m: MCP7940M) -> None:
    with pytest.raises(ValueError, match="tm_min"):
        rtc_m.alarm1 = (_t(minute=60), AlarmMatch.MINUTES)


def test_alarm_status_clear_preserves_configuration(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.alarm1 = (_t(wday=6), AlarmMatch.WEEKDAY)
    fake_m.set_flag(0x14, 0x08)
    assert rtc_m.alarm1_status
    rtc_m.alarm1_status = False
    assert not rtc_m.alarm1_status
    assert rtc_m.alarm1[1] == AlarmMatch.WEEKDAY
    assert rtc_m.alarm1[0].tm_wday == 6


def test_alarm_status_cannot_be_set(rtc_m: MCP7940M) -> None:
    with pytest.raises(ValueError, match="cleared"):
        rtc_m.alarm0_status = True


def test_alarm_status_flags_are_independent(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    fake_m.set_flag(0x0D, 0x08)
    fake_m.set_flag(0x14, 0x08)
    rtc_m.alarm0_status = False
    assert not rtc_m.alarm0_status
    assert rtc_m.alarm1_status


def test_alarm_interrupt_enables(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.alarm0_interrupt = True
    rtc_m.alarm1_interrupt = True
    assert fake_m.registers[0x07] & 0x30 == 0x30
    rtc_m.alarm0_interrupt = False
    assert not rtc_m.alarm0_interrupt
    assert rtc_m.alarm1_interrupt


def test_alarm_polarity_is_shared(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.alarm_polarity = True
    assert fake_m.registers[0x0D] & 0x80
    assert fake_m._read_register(0x14) & 0x80  # ALM1WKDAY mirror
    rtc_m.alarm_polarity = False
    assert not rtc_m.alarm_polarity


# -- multifunction pin --


def test_mfp_mode_priority(rtc_m: MCP7940M) -> None:
    assert rtc_m.mfp_mode == MFPMode.GENERAL_PURPOSE_OUTPUT
    rtc_m.alarm1_interrupt = True
    assert rtc_m.mfp_mode == MFPMode.ALARM_INTERRUPT
    rtc_m.square_wave = SquareWave.HZ_1
    assert rtc_m.mfp_mode == MFPMode.SQUARE_WAVE


@pytest.mark.parametrize("frequency", [SquareWave.HZ_1, SquareWave.HZ_4096, SquareWave.HZ_8192, SquareWave.HZ_32768])
def test_square_wave_round_trip(fake_m: FakeMCP7940, rtc_m: MCP7940M, frequency: int) -> None:
    rtc_m.square_wave = frequency
    assert rtc_m.square_wave == frequency
    assert fake_m.registers[0x07] & 0x43 == 0x40 | frequency


def test_square_wave_disable_keeps_other_bits(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.alarm0_interrupt = True
    rtc_m.square_wave = SquareWave.HZ_8192
    rtc_m.square_wave = SquareWave.DISABLED
    assert rtc_m.square_wave == SquareWave.DISABLED
    assert rtc_m.alarm0_interrupt
    assert fake_m.registers[0x07] & 0x80  # OUT untouched


@pytest.mark.parametrize("value", [-2, 4])
def test_square_wave_rejects_invalid(rtc_m: MCP7940M, value: int) -> None:
    with pytest.raises(ValueError, match="square_wave"):
        rtc_m.square_wave = value


def test_general_purpose_output(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    assert rtc_m.general_purpose_output  # OUT=1 at power-on
    rtc_m.general_purpose_output = False
    assert not fake_m.registers[0x07] & 0x80
    rtc_m.general_purpose_output = True
    assert rtc_m.general_purpose_output


# -- digital trimming --


@pytest.mark.parametrize(("value", "register"), [(0, 0x00), (5, 0x85), (-5, 0x05), (127, 0xFF), (-127, 0x7F)])
def test_calibration_encoding(fake_m: FakeMCP7940, rtc_m: MCP7940M, value: int, register: int) -> None:
    rtc_m.calibration = value
    assert fake_m.registers[0x08] == register
    assert rtc_m.calibration == value


@pytest.mark.parametrize("value", [-128, 128])
def test_calibration_rejects_out_of_range(rtc_m: MCP7940M, value: int) -> None:
    with pytest.raises(ValueError, match="calibration"):
        rtc_m.calibration = value


def test_calibration_from_drift() -> None:
    # Gaining 1 s/day is ~11.57 ppm fast: subtract ~11 steps of ~1.017 ppm.
    assert calibration_from_drift(1, 86_400) == -11
    assert calibration_from_drift(-1, 86_400) == 11
    assert calibration_from_drift(0, 3600) == 0


def test_calibration_from_drift_rejects_bad_input() -> None:
    with pytest.raises(ValueError, match="positive"):
        calibration_from_drift(1, 0)
    with pytest.raises(ValueError, match="calibration"):
        calibration_from_drift(20, 86_400)  # ~231 ppm, beyond the trim range


def test_calibration_from_frequency() -> None:
    # 4096.04 Hz measured on a 4096 Hz output: fast, so subtract (Equation 5-2).
    assert calibration_from_frequency(4096, 4096.04) == -10
    assert calibration_from_frequency(4096, 4095.96) == 10
    with pytest.raises(ValueError, match="positive"):
        calibration_from_frequency(0, 1)


def test_coarse_trim_and_external_clock(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.coarse_trim = True
    assert fake_m.registers[0x07] & 0x04
    assert rtc_m.coarse_trim
    rtc_m.coarse_trim = False
    assert not rtc_m.coarse_trim
    rtc_m.external_clock_input = True
    assert rtc_m.external_clock_input
    assert not rtc_m.lost_power


# -- SRAM --


def test_sram_length_and_power_on_contents(rtc_m: MCP7940M) -> None:
    assert len(rtc_m.sram) == 64
    assert rtc_m.sram[:] == bytearray([0xA5] * 64)


def test_sram_item_access(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    rtc_m.sram[0] = 0x12
    rtc_m.sram[-1] = 0x34
    assert fake_m.registers[0x20] == 0x12
    assert fake_m.registers[0x5F] == 0x34
    assert rtc_m.sram[0] == 0x12
    assert rtc_m.sram[63] == 0x34


@pytest.mark.parametrize("index", [64, -65])
def test_sram_index_out_of_range(rtc_m: MCP7940M, index: int) -> None:
    with pytest.raises(IndexError):
        _ = rtc_m.sram[index]
    with pytest.raises(IndexError):
        rtc_m.sram[index] = 0


def test_sram_rejects_bad_values(rtc_m: MCP7940M) -> None:
    with pytest.raises(ValueError, match="SRAM byte"):
        rtc_m.sram[0] = 256
    with pytest.raises(TypeError):
        rtc_m.sram[0] = b"\x01"
    with pytest.raises(TypeError):
        rtc_m.sram[0:1] = 1


def test_sram_contiguous_slice_is_one_transaction(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    fake_m.transactions.clear()
    rtc_m.sram[10:20] = bytes(range(10))
    assert fake_m.writes() == [(0x2A, bytes(range(10)))]
    fake_m.transactions.clear()
    assert rtc_m.sram[10:20] == bytearray(range(10))
    assert len(fake_m.transactions) == 1


def test_sram_extended_slices_match_bytearray(rtc_m: MCP7940M) -> None:
    reference = bytearray(range(64))
    rtc_m.sram[:] = bytes(reference)
    for key in [slice(None, None, 2), slice(50, 10, -3), slice(-5, None), slice(None, None, -1), slice(5, 5)]:
        assert rtc_m.sram[key] == reference[key]
        replacement = bytes(0xF0 | (i & 0x0F) for i in range(len(reference[key])))
        reference[key] = replacement
        rtc_m.sram[key] = replacement
        assert rtc_m.sram[:] == reference


def test_sram_slice_length_mismatch(rtc_m: MCP7940M) -> None:
    with pytest.raises(ValueError, match="exactly 2 bytes"):
        rtc_m.sram[0:2] = b"\x00"


def test_sram_zero_step(rtc_m: MCP7940M) -> None:
    with pytest.raises(ValueError, match="zero"):
        _ = rtc_m.sram[::0]


def test_sram_does_not_touch_rtcc_registers(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    before = bytes(fake_m.registers[:0x20])
    rtc_m.sram[:] = bytes(64)
    assert bytes(fake_m.registers[:0x20]) == before


# -- MCP7940N battery backup --


def test_mcp7940m_has_no_battery_features(rtc_m: MCP7940M) -> None:
    assert not hasattr(rtc_m, "battery_backup_enabled")
    assert not hasattr(rtc_m, "power_down_time")


def test_battery_backup_toggle(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.datetime = _t(wday=4)
    rtc_n.battery_backup_enabled = True
    assert rtc_n.battery_backup_enabled
    assert fake_n.registers[0x03] & 0x08
    assert rtc_n.datetime.tm_wday == 4  # weekday preserved
    rtc_n.battery_backup_enabled = False
    assert not rtc_n.battery_backup_enabled


def test_battery_backup_write_waits_out_midnight(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.datetime = _t(hour=23, minute=59, second=59, wday=2)
    reads = {"n": 0}

    def tick_once(_register: int) -> None:
        reads["n"] += 1
        if reads["n"] == 2:
            fake_n.tick()

    fake_n.before_read.append(tick_once)
    rtc_n.battery_backup_enabled = True
    assert rtc_n.datetime.tm_wday == 3  # rolled over to the next day, not clobbered back


def test_power_failed_clear(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.battery_backup_enabled = True
    fake_n.set_flag(0x03, 0x10)
    assert rtc_n.power_failed
    rtc_n.power_failed = False
    assert not rtc_n.power_failed
    assert rtc_n.battery_backup_enabled
    with pytest.raises(ValueError, match="cleared"):
        rtc_n.power_failed = True


def test_timestamps_none_without_power_failure(rtc_n: MCP7940N) -> None:
    assert rtc_n.power_down_time is None
    assert rtc_n.power_up_time is None


def _load_power_failure(
    fake: FakeMCP7940,
    down: tuple[int, int, int, int, int],
    up: tuple[int, int, int, int, int],
) -> None:
    for base, (month, mday, hour, minute, weekday) in ((0x18, down), (0x1C, up)):
        fake.registers[base] = mcp7940._bin2bcd(minute)
        fake.registers[base + 1] = mcp7940._bin2bcd(hour)
        fake.registers[base + 2] = mcp7940._bin2bcd(mday)
        fake.registers[base + 3] = (weekday << 5) | mcp7940._bin2bcd(month)
    fake.set_flag(0x03, 0x10)


def test_timestamps_decode(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.datetime = _t(year=2026, month=12, mday=1, hour=13)
    _load_power_failure(fake_n, (11, 30, 22, 5, 1), (12, 1, 8, 15, 2))
    down = rtc_n.power_down_time
    up = rtc_n.power_up_time
    assert down is not None
    assert up is not None
    assert tuple(down)[:8] == (2026, 11, 30, 22, 5, 0, 0, 334)
    assert tuple(up)[:7] == (2026, 12, 1, 8, 15, 0, 1)


def test_timestamp_year_inferred_across_new_year(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.datetime = _t(year=2027, month=1, mday=2, hour=9, wday=5)
    _load_power_failure(fake_n, (12, 31, 23, 50, 4), (1, 2, 8, 0, 6))
    down = rtc_n.power_down_time
    up = rtc_n.power_up_time
    assert down is not None
    assert up is not None
    assert down.tm_year == 2026
    assert up.tm_year == 2027


def test_timestamps_decode_twelve_hour(fake_n: FakeMCP7940, rtc_n: MCP7940N) -> None:
    rtc_n.datetime = _t()
    _load_power_failure(fake_n, (11, 30, 1, 0, 1), (11, 30, 2, 0, 1))
    fake_n.registers[0x19] = 0x40 | 0x20 | 0x11  # 11 PM in 12-hour format
    down = rtc_n.power_down_time
    assert down is not None
    assert down.tm_hour == 23


def test_mcp7940m_ignores_vbaten_bit(fake_m: FakeMCP7940, rtc_m: MCP7940M) -> None:
    # Bits 4-3 of RTCWKDAY are unimplemented on the M; the datetime setter's VBATEN carry-over
    # must be harmless there.
    rtc_m.datetime = _t()
    assert fake_m.registers[0x03] & 0x18 == 0
