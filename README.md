# circuitpython-mcp7940

[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Ruff](https://img.shields.io/endpoint?url=https://raw.githubusercontent.com/astral-sh/ruff/main/assets/badge/v2.json)](https://github.com/astral-sh/ruff)

CircuitPython driver for the Microchip [MCP7940M](https://www.microchip.com/en-us/product/MCP7940M) and
[MCP7940N](https://www.microchip.com/en-us/product/MCP7940N) I2C real-time clock/calendars.

> **Status: not yet hardware-verified.** The driver is written against the datasheets and tested on the host against a
> register-level model of the chip, but hasn't run on real silicon yet. It won't be published to PyPI until it has.
> The `examples/hw_*.py` scripts are the checks it has to pass first.

`MCP7940M` implements the full shared register map and is the base class. `MCP7940N` subclasses it, adding the VBAT
backup supply and power-fail time-stamps, the two features the MCP7940M doesn't have.

## Relationship to Adafruit's RTC drivers

The public API follows the shape of Adafruit's RTC drivers ([`adafruit_ds3231`](https://github.com/adafruit/Adafruit_CircuitPython_DS3231),
[`adafruit_pcf8523`](https://github.com/adafruit/Adafruit_CircuitPython_PCF8523)): a `datetime` property holding a
`time.struct_time`, `lost_power`, and `alarmN` / `alarmN_interrupt` / `alarmN_status`. So code written against those
needs few changes, and an instance works with `rtc.set_time_source()`. The chips aren't register-compatible, and a
few things differ on purpose:

- **Alarms are numbered 0 and 1**, matching the datasheet's ALM0/ALM1, not Adafruit's 1 and 2.
- **Alarms take an `AlarmMatch`, not a frequency string.** The DS3231's `"daily"` compares hours, minutes *and*
  seconds. The MCP7940's masks compare a *single* field (or all of them), so `AlarmMatch.HOURS` fires at the start of
  the given hour. A string like `"daily"` would hide that difference.
- **`lost_power` is read-only.** It means "the oscillator hasn't been started since power-on". Setting `datetime`
  is what clears it.

## Supported features

✅ Supported &nbsp;&nbsp; 🚫 Not present on this chip

| Feature                                                          | MCP7940M | MCP7940N |
| ---------------------------------------------------------------- | :------: | :------: |
| Date/time (`datetime`), 2000-2099, leap years                    |    ✅    |    ✅    |
| `lost_power`, `oscillator_enabled`, `oscillator_running`         |    ✅    |    ✅    |
| External 32.768 kHz clock input (`external_clock_input`)         |    ✅    |    ✅    |
| Two alarms (`alarm0`/`alarm1`, `_interrupt`, `_status`)          |    ✅    |    ✅    |
| Alarm output polarity (`alarm_polarity`)                         |    ✅    |    ✅    |
| Square wave output on MFP (`square_wave`)                        |    ✅    |    ✅    |
| General-purpose output on MFP (`general_purpose_output`)         |    ✅    |    ✅    |
| MFP mode readback (`mfp_mode`)                                   |    ✅    |    ✅    |
| Digital trimming (`calibration`, `coarse_trim`) + helpers        |    ✅    |    ✅    |
| 64-byte SRAM (`sram`, sliceable)                                 |    ✅    |    ✅    |
| Battery backup enable (`battery_backup_enabled`)                 |    🚫    |    ✅    |
| Power-fail flag and time-stamps (`power_failed`, `power_*_time`) |    🚫    |    ✅    |

## Usage

```python
import time

import board

from mcp7940 import MCP7940M, AlarmMatch

rtc = MCP7940M(board.I2C())

if rtc.lost_power:
    # The chip powers up stopped, at 2001-01-01. Setting the time starts the oscillator.
    rtc.datetime = time.struct_time((2026, 12, 1, 13, 45, 0, 1, -1, -1))

print(rtc.datetime)

# Alarm 0: once an hour, at minute 30 (for that whole minute).
rtc.alarm0 = (time.struct_time((2000, 1, 1, 0, 30, 0, 0, -1, -1)), AlarmMatch.MINUTES)
rtc.alarm0_interrupt = True
# ...later:
if rtc.alarm0_status:
    rtc.alarm0_status = False

# 64 bytes of SRAM, indexable like a bytearray.
rtc.sram[0:4] = b"boot"
```

Constructing the driver writes nothing to the chip, so restarting the host never disturbs a running clock.

## Chip behaviors worth knowing

These come straight from the datasheets and catch people out:

- **Writing RTCWKDAY clears the MCP7940N's power-fail flag and time-stamps.** Setting `datetime`, changing
  `battery_backup_enabled`, and clearing `power_failed` all write that register. Read `power_down_time` /
  `power_up_time` first.
- **Writing an alarm's weekday register clears its flag.** Setting an alarm, clearing its status, and changing
  `alarm_polarity` (stored in alarm 0's register) all do this.
- **Alarm matches are levels, not edges.** An `AlarmMatch.HOURS` alarm matches for the whole hour. Clear its flag
  during that hour and the chip sets it again right away.
- **With `alarm_polarity = False` (active-low) and both alarms enabled, MFP only asserts when *both* flags are set.**
  Active-high ORs them (datasheet Table 5-10).
- **MFP is open-drain** and needs a pull-up (the datasheet suggests 10 kΩ to VCC).
- **The time-stamps have no year or seconds.** The driver infers the year as the most recent one that doesn't put
  the time-stamp in the future.
- **Read-modify-writes of ticking registers race the clock.** The driver waits out any `:59` second before
  rewriting RTCSEC or RTCWKDAY, so a minute or midnight carry can't land between its read and its write.

## Calibration

`calibration` is the OSCTRIM register as a signed value, -127..127. Positive values add clocks to fix a clock that runs
slow, negative values subtract clocks to fix one that runs fast, about 1.017 ppm per step. Two helpers implement the
datasheet's calibration equations:

```python
from mcp7940 import calibration_from_drift, calibration_from_frequency

rtc.calibration = calibration_from_drift(seconds_gained=3, elapsed_seconds=7 * 86_400)
rtc.calibration = calibration_from_frequency(ideal_hz=4096, measured_hz=4096.02)
```

## Datasheets

Driver code cites the Microchip datasheets **DS20002292C** (MCP7940M) and **DS20005010J** (MCP7940N). They aren't
redistributed here. [`datasheets/README.md`](datasheets/README.md) lists where to get them and the SHA-256 of the
exact copies the driver was written against.

## Development

```bash
uv sync                      # install dev dependencies
uv run pytest                # host-side tests against the register-level fake in tests/conftest.py
uv run ruff check --fix      # lint
uv run ruff format           # format
uv run ty check              # typecheck
uv run pre-commit run --all-files
```

On hardware: copy `mcp7940/` into the board's `lib/`, plus `examples/hw_checks.py` and one of the `hw_*_check.py`
entry points. Edit the pins and class at the top of the entry point, then run it.

## License

MIT. See [LICENSE](LICENSE).
