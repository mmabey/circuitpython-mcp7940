"""Check that the clock keeps running across a host restart (and, on an MCP7940N with a
backup supply, across loss of primary power).

Run it, restart or power-cycle as described below, then run it again:

- **Host restart only** (press the MCU's reset button, or soft-reload): the RTC stays powered,
  so the second run should report the marker found and the time still valid and advancing.
- **Remove the RTC's power** too: on an MCP7940M (no backup supply) the second run should
  report `lost_power` and no marker, since the SRAM and time reset at power-on. On an
  MCP7940N with a backup battery and `battery_backup_enabled` set, the time and marker
  survive, and `power_down_time` / `power_up_time` record the outage.

The first run sets the clock to a fixed time if it isn't already running, and writes a marker
into the last 4 bytes of SRAM.
"""

import time

import board

from mcp7940 import MCP7940N

_MARKER = b"M794"
_MARKER_SLICE = slice(60, 64)

i2c = board.I2C()
rtc = MCP7940N(i2c)  # or MCP7940M; the N-only lines below are skipped for it


def _fmt(t: time.struct_time) -> str:
    return f"{t.tm_year:04d}-{t.tm_mon:02d}-{t.tm_mday:02d} {t.tm_hour:02d}:{t.tm_min:02d}:{t.tm_sec:02d}"


marker_found = rtc.sram[_MARKER_SLICE] == bytearray(_MARKER)
print(f"marker in SRAM: {marker_found}")
print(f"lost_power: {rtc.lost_power}  oscillator_running: {rtc.oscillator_running}")
if not rtc.lost_power:
    first = rtc.datetime
    time.sleep(2)
    print(f"time: {_fmt(first)} -> {_fmt(rtc.datetime)} (should advance ~2 s)")
if isinstance(rtc, MCP7940N):
    print(f"battery_backup_enabled: {rtc.battery_backup_enabled}  power_failed: {rtc.power_failed}")
    if (down := rtc.power_down_time) and (up := rtc.power_up_time):
        print(f"power down: {_fmt(down)}  power up: {_fmt(up)}")

if rtc.lost_power:
    rtc.datetime = time.struct_time((2026, 6, 15, 12, 0, 0, 0, -1, -1))
    print("clock was not running: set to 2026-06-15 12:00:00")
rtc.sram[_MARKER_SLICE] = _MARKER
print("marker written. Restart or power-cycle as described in this file's docstring, then run again.")
