"""Hardware-in-the-loop checks for the MCP7940M/MCP7940N, run against real silicon.

Host-side `tests/` cover register encoding, validation, and the datasheet procedures against a
register-level fake; these checks cover what only real hardware can show: that the crystal
starts, the counters tick and carry, the alarm comparator fires, and MFP actually moves. Each
``check_*`` function takes an already-constructed driver instance, so the same checks run from
`hw_sanity_check.py` or from a project's own wiring-specific entry point.

`run_all()` overwrites the clock while it runs, then restores it (corrected for elapsed time)
if it held a valid time beforehand. SRAM, trim and MFP settings are saved and restored too.
"""

import time

try:
    from typing import TYPE_CHECKING
except ImportError:
    TYPE_CHECKING = False

from mcp7940 import MCP7940M, MCP7940N, AlarmMatch, MFPMode, SquareWave

if TYPE_CHECKING:
    from collections.abc import Callable

    from digitalio import DigitalInOut

_OSCILLATOR_START_TIMEOUT_S = 5.0  # crystals can take a while; datasheet gives no maximum
_TICK_WAIT_S = 2.5
_ALARM_LEAD_S = 3
_ALARM_TIMEOUT_S = 6.0
_POLL_INTERVAL_S = 0.05
_EDGE_COUNT_WINDOW_S = 3.2
_EXPECTED_EDGES_1HZ = (3, 4)
_PIN_SETTLE_S = 0.05


def _report(name: str, passed: bool, detail: str = "") -> bool:
    status = "PASS" if passed else "FAIL"
    suffix = f" - {detail}" if detail else ""
    print(f"[{status}] {name}{suffix}")
    return passed


def _fmt(t: time.struct_time) -> str:
    return f"{t.tm_year:04d}-{t.tm_mon:02d}-{t.tm_mday:02d} {t.tm_hour:02d}:{t.tm_min:02d}:{t.tm_sec:02d} w{t.tm_wday}"


def _st(year: int, month: int, mday: int, hour: int, minute: int, second: int, wday: int) -> time.struct_time:  # noqa: PLR0913, PLR0917
    return time.struct_time((year, month, mday, hour, minute, second, wday, -1, -1))


def _wait_until(predicate: "Callable[[], bool]", timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(_POLL_INTERVAL_S)
    return False


def check_oscillator_starts(rtc: MCP7940M) -> bool:
    """Set a time and confirm OSCRUN comes up: the crystal (or external clock) really runs."""
    rtc.datetime = _st(2026, 6, 15, 12, 0, 0, 0)
    started = _wait_until(lambda: rtc.oscillator_running, _OSCILLATOR_START_TIMEOUT_S)
    return _report("oscillator starts", started and not rtc.lost_power)


def check_time_ticks(rtc: MCP7940M) -> bool:
    """Confirm the seconds counter advances at roughly real-time speed."""
    rtc.datetime = _st(2026, 6, 15, 12, 0, 0, 0)
    time.sleep(_TICK_WAIT_S)
    elapsed = rtc.datetime.tm_sec
    return _report("time ticks", elapsed in {2, 3}, f"{elapsed}s after {_TICK_WAIT_S}s")


def check_year_rollover(rtc: MCP7940M) -> bool:
    """Confirm the full carry chain: seconds through year, plus the weekday counter."""
    rtc.datetime = _st(2026, 12, 31, 23, 59, 58, 3)
    time.sleep(_TICK_WAIT_S)
    now = rtc.datetime
    ok = (now.tm_year, now.tm_mon, now.tm_mday, now.tm_hour, now.tm_min, now.tm_wday) == (2027, 1, 1, 0, 0, 4)
    return _report("year rollover", ok, _fmt(now))


def check_leap_day(rtc: MCP7940M) -> bool:
    """Confirm Feb 28 -> Feb 29 in a leap year, and the chip's LPYR flag agrees."""
    rtc.datetime = _st(2028, 2, 28, 23, 59, 58, 0)
    time.sleep(_TICK_WAIT_S)
    now = rtc.datetime
    ok = (now.tm_mon, now.tm_mday) == (2, 29) and rtc.is_leap_year
    return _report("leap day", ok, f"{_fmt(now)} LPYR={rtc.is_leap_year}")


def check_reset_preserves_time(rtc: MCP7940M) -> bool:
    """Setting the time while running exercises the stop/wait-OSCRUN/load/start procedure."""
    rtc.datetime = _st(2026, 6, 15, 12, 0, 0, 0)
    _wait_until(lambda: rtc.oscillator_running, _OSCILLATOR_START_TIMEOUT_S)
    try:
        rtc.datetime = _st(2026, 6, 15, 18, 30, 0, 0)
    except RuntimeError as error:
        return _report("re-set while running", passed=False, detail=str(error))
    now = rtc.datetime
    return _report("re-set while running", (now.tm_hour, now.tm_min) == (18, 30), _fmt(now))


def check_sram_round_trip(rtc: MCP7940M) -> bool:
    """Write a pattern across all 64 SRAM bytes, read it back, then restore the original."""
    saved = rtc.sram[:]
    pattern = bytes((i * 37 + 11) & 0xFF for i in range(64))
    rtc.sram[:] = pattern
    whole = rtc.sram[:] == bytearray(pattern)
    rtc.sram[5] = 0x5A
    single = rtc.sram[5] == 0x5A
    rtc.sram[:] = saved
    return _report("SRAM round trip", whole and single)


def check_trim_round_trip(rtc: MCP7940M) -> bool:
    """Confirm OSCTRIM sign/magnitude encoding lands in the real register."""
    saved = rtc.calibration
    results = []
    for value in (-127, -5, 0, 5, 127):
        rtc.calibration = value
        results.append(rtc.calibration == value)
    rtc.calibration = saved
    return _report("calibration round trip", all(results))


def check_alarm_fires(rtc: MCP7940M) -> bool:
    """Arm alarm 0 on a seconds match a few seconds out and wait for ALM0IF."""
    saved_interrupt = rtc.alarm0_interrupt
    rtc.datetime = _st(2026, 6, 15, 12, 0, 0, 0)
    rtc.alarm0 = (_st(2026, 6, 15, 12, 0, _ALARM_LEAD_S, 0), AlarmMatch.SECONDS)
    rtc.alarm0_interrupt = True
    early = rtc.alarm0_status
    fired = _wait_until(lambda: rtc.alarm0_status, _ALARM_TIMEOUT_S)
    when = rtc.datetime.tm_sec
    rtc.alarm0_interrupt = saved_interrupt
    rtc.alarm0_status = False
    ok = fired and not early and when >= _ALARM_LEAD_S
    return _report("alarm 0 fires", ok, f"flag seen at :{when:02d}")


def check_alarm1_fires(rtc: MCP7940M) -> bool:
    """Same as `check_alarm_fires` for alarm 1, which has its own register block and flag."""
    saved_interrupt = rtc.alarm1_interrupt
    rtc.datetime = _st(2026, 6, 15, 12, 0, 0, 0)
    rtc.alarm1 = (_st(2026, 6, 15, 12, 0, _ALARM_LEAD_S, 0), AlarmMatch.SECONDS)
    rtc.alarm1_interrupt = True
    fired = _wait_until(lambda: rtc.alarm1_status, _ALARM_TIMEOUT_S)
    rtc.alarm1_interrupt = saved_interrupt
    rtc.alarm1_status = False
    return _report("alarm 1 fires", fired)


def check_mfp_mode_registers(rtc: MCP7940M) -> bool:
    """Register-level MFP mode selection (pin behavior is in the interactive checks)."""
    saved = (rtc.square_wave, rtc.alarm0_interrupt, rtc.alarm1_interrupt)
    rtc.square_wave = SquareWave.DISABLED
    rtc.alarm0_interrupt = False
    rtc.alarm1_interrupt = False
    gpo = rtc.mfp_mode == MFPMode.GENERAL_PURPOSE_OUTPUT
    rtc.alarm0_interrupt = True
    alarm = rtc.mfp_mode == MFPMode.ALARM_INTERRUPT
    rtc.square_wave = SquareWave.HZ_4096
    square = rtc.mfp_mode == MFPMode.SQUARE_WAVE and rtc.square_wave == SquareWave.HZ_4096
    rtc.square_wave, rtc.alarm0_interrupt, rtc.alarm1_interrupt = saved
    return _report("MFP mode registers", gpo and alarm and square)


def check_battery_backup_bit(rtc: MCP7940N) -> bool:
    """MCP7940N only: VBATEN round-trips without disturbing the weekday."""
    saved = rtc.battery_backup_enabled
    weekday = rtc.datetime.tm_wday
    rtc.battery_backup_enabled = not saved
    flipped = rtc.battery_backup_enabled == (not saved)
    rtc.battery_backup_enabled = saved
    restored = rtc.battery_backup_enabled == saved
    return _report("VBATEN round trip", flipped and restored and rtc.datetime.tm_wday == weekday)


def _snapshot(rtc: MCP7940M) -> "tuple[time.struct_time | None, float]":
    return (None if rtc.lost_power else rtc.datetime), time.monotonic()


def _restore(rtc: MCP7940M, snapshot: "tuple[time.struct_time | None, float]") -> None:
    saved, taken_at = snapshot
    if saved is None:
        print("(clock held no valid time before the checks; left at the last test value)")
        return
    elapsed = round(time.monotonic() - taken_at)
    rtc.datetime = time.localtime(time.mktime(saved) + elapsed)
    print(f"(clock restored to {_fmt(rtc.datetime)}, corrected for {elapsed}s of checks)")


def run_all(rtc: MCP7940M) -> bool:
    """Run every non-interactive check. Returns True only if all of them passed."""
    snapshot = _snapshot(rtc)
    results = [
        check_oscillator_starts(rtc),
        check_time_ticks(rtc),
        check_year_rollover(rtc),
        check_leap_day(rtc),
        check_reset_preserves_time(rtc),
        check_sram_round_trip(rtc),
        check_trim_round_trip(rtc),
        check_alarm_fires(rtc),
        check_alarm1_fires(rtc),
        check_mfp_mode_registers(rtc),
    ]
    if isinstance(rtc, MCP7940N):
        results.append(check_battery_backup_bit(rtc))
    _restore(rtc, snapshot)
    main_msg = f"{sum(results)}/{len(results)} checks passed"
    sep = f"\n{'-' * len(main_msg)}\n"
    print(f"\n{sep}{main_msg}{sep}\n")
    return all(results)


# -- interactive checks: need MFP wired to a GPIO with a pull-up --


def _count_rising_edges(pin: "DigitalInOut", window_s: float) -> int:
    edges = 0
    last = pin.value
    deadline = time.monotonic() + window_s
    while time.monotonic() < deadline:
        value = pin.value
        if value and not last:
            edges += 1
        last = value
    return edges


def check_mfp_square_wave(rtc: MCP7940M, mfp_pin: "DigitalInOut") -> bool:
    """Count rising edges of the 1 Hz output on MFP over ~3 s."""
    saved = rtc.square_wave
    rtc.square_wave = SquareWave.HZ_1
    edges = _count_rising_edges(mfp_pin, _EDGE_COUNT_WINDOW_S)
    rtc.square_wave = saved
    return _report("MFP 1 Hz square wave", edges in _EXPECTED_EDGES_1HZ, f"{edges} edges in {_EDGE_COUNT_WINDOW_S}s")


def check_mfp_general_purpose_output(rtc: MCP7940M, mfp_pin: "DigitalInOut") -> bool:
    """Drive MFP low and release it via OUT, reading the pin each time."""
    saved = (rtc.square_wave, rtc.alarm0_interrupt, rtc.alarm1_interrupt, rtc.general_purpose_output)
    rtc.square_wave = SquareWave.DISABLED
    rtc.alarm0_interrupt = False
    rtc.alarm1_interrupt = False
    rtc.general_purpose_output = False
    time.sleep(_PIN_SETTLE_S)
    low = not mfp_pin.value
    rtc.general_purpose_output = True
    time.sleep(_PIN_SETTLE_S)
    high = bool(mfp_pin.value)
    rtc.square_wave, rtc.alarm0_interrupt, rtc.alarm1_interrupt, rtc.general_purpose_output = saved
    return _report("MFP general-purpose output", low and high, f"low={low} high={high}")


def check_mfp_alarm_interrupt(rtc: MCP7940M, mfp_pin: "DigitalInOut") -> bool:
    """Arm alarm 0 (active-low) and watch MFP assert when it matches, then release on clear."""
    saved_sqw = rtc.square_wave
    saved_polarity = rtc.alarm_polarity
    rtc.square_wave = SquareWave.DISABLED
    rtc.alarm_polarity = False
    rtc.datetime = _st(2026, 6, 15, 12, 0, 0, 0)
    rtc.alarm0 = (_st(2026, 6, 15, 12, 0, _ALARM_LEAD_S, 0), AlarmMatch.SECONDS)
    rtc.alarm0_interrupt = True
    idle_high = bool(mfp_pin.value)
    asserted = _wait_until(lambda: not mfp_pin.value, _ALARM_TIMEOUT_S)
    rtc.alarm0_interrupt = False
    rtc.alarm0_status = False
    time.sleep(_PIN_SETTLE_S)
    rtc.alarm_polarity = saved_polarity
    rtc.square_wave = saved_sqw
    return _report("MFP alarm interrupt", idle_high and asserted, f"idle_high={idle_high} asserted={asserted}")


def run_interactive(rtc: MCP7940M, mfp_pin: "DigitalInOut") -> bool:
    """Run the checks that watch MFP on a GPIO. Returns True only if all of them passed.

    MFP is open-drain: the GPIO needs a pull-up (the datasheet suggests 10 k to VCC), either
    external or the MCU's internal one.
    """
    snapshot = _snapshot(rtc)
    results = [
        check_mfp_general_purpose_output(rtc, mfp_pin),
        check_mfp_square_wave(rtc, mfp_pin),
        check_mfp_alarm_interrupt(rtc, mfp_pin),
    ]
    _restore(rtc, snapshot)
    main_msg = f"{sum(results)}/{len(results)} interactive checks passed"
    sep = f"\n{'-' * len(main_msg)}\n"
    print(f"\n{sep}{main_msg}{sep}\n")
    return all(results)
