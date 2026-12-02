"""CircuitPython driver for the Microchip MCP7940M/MCP7940N I2C real-time clock/calendars.

Register map, bit semantics, and procedures are taken from the Microchip datasheets
DS20002292C (MCP7940M) and DS20005010J (MCP7940N). Section references in comments below are
to DS20005010J unless noted; the MCP7940M datasheet uses the same register layout with the
battery-backup features removed.

A few chip behaviors shape this driver and are worth knowing as a user:

- Writing the RTCWKDAY register (0x03) always clears the MCP7940N's PWRFAIL flag *and* its
  power-fail time-stamp registers. Setting `datetime`, toggling `battery_backup_enabled`, or
  clearing `power_failed` all write RTCWKDAY, so read `power_down_time`/`power_up_time` first.
- Writing an ALMxWKDAY register always clears that alarm's interrupt flag. Setting an alarm,
  clearing its status, or changing `alarm_polarity` (which lives in ALM0WKDAY) all write it.
- Alarm matches are level conditions, not edges: an hours-match alarm stays "matched" for the
  whole hour, so clearing its flag during that hour sets it again immediately.
- Nothing is written to the chip on construction, so restarting the host never disturbs the
  running clock.
"""

import time

try:
    from typing import TYPE_CHECKING
except ImportError:
    TYPE_CHECKING = False

from micropython import const

if TYPE_CHECKING:
    from time import struct_time

    from busio import I2C

__version__ = "0.1.0"
__repo__ = "https://github.com/mmabey/circuitpython-mcp7940.git"

# -- I2C address (fixed, control byte '1101111x' - section 4.1.2) --
_DEFAULT_I2C_ADDRESS = const(0x6F)

# -- Register addresses (Table 5-1) --
_REG_RTCSEC = const(0x00)
_REG_RTCHOUR = const(0x02)
_REG_RTCWKDAY = const(0x03)
_REG_RTCMTH = const(0x05)
_REG_CONTROL = const(0x07)
_REG_OSCTRIM = const(0x08)
_REG_ALM0SEC = const(0x0A)
_REG_ALM1SEC = const(0x11)
_REG_PWRDNMIN = const(0x18)
_REG_PWRUPMIN = const(0x1C)
_SRAM_START = const(0x20)
_SRAM_SIZE = const(64)

# Offsets from an alarm's ALMxSEC register to the rest of its block.
_ALM_WKDAY_OFFSET = const(3)
_ALM_BLOCK_SIZE = const(6)

# -- Bit fields --
_RTCSEC_ST = const(0x80)
_SEC_MASK = const(0x7F)
_MIN_MASK = const(0x7F)
_HOUR_12H = const(0x40)
_HOUR_PM = const(0x20)
_HOUR_12H_VALUE_MASK = const(0x1F)
_HOUR_24H_VALUE_MASK = const(0x3F)
_RTCWKDAY_OSCRUN = const(0x20)
_RTCWKDAY_PWRFAIL = const(0x10)
_RTCWKDAY_VBATEN = const(0x08)
_WKDAY_MASK = const(0x07)
_DATE_MASK = const(0x3F)
_MONTH_MASK = const(0x1F)
_RTCMTH_LPYR = const(0x20)
_CONTROL_OUT = const(0x80)
_CONTROL_SQWEN = const(0x40)
_CONTROL_ALM1EN = const(0x20)
_CONTROL_ALM0EN = const(0x10)
_CONTROL_EXTOSC = const(0x08)
_CONTROL_CRSTRIM = const(0x04)
_CONTROL_SQWFS_MASK = const(0x03)
_OSCTRIM_SIGN = const(0x80)
_OSCTRIM_VALUE_MASK = const(0x7F)
_ALMWKDAY_ALMPOL = const(0x80)
_ALMWKDAY_MSK_MASK = const(0x70)
_ALMWKDAY_MSK_SHIFT = const(4)
_ALMWKDAY_IF = const(0x08)
_PWRMTH_WKDAY_SHIFT = const(5)

# -- Value ranges --
_YEAR_BASE = const(2000)
_YEAR_MAX = const(2099)
_MAX_SECOND = const(59)
_MAX_MINUTE = const(59)
_MAX_HOUR = const(23)
_MAX_WDAY = const(6)
_MONTHS = const(12)
_FEBRUARY = const(2)
_HOURS_PER_HALF_DAY = const(12)
_MAX_TRIM = const(127)

# -- Timing --
# The oscillator-stopped flag (OSCRUN) clears after no oscillator cycles for TOSF (1 ms
# minimum, no maximum given - Table 1-3, parameter 17). Poll in 1 ms steps, giving up after
# 100 ms: far longer than a healthy chip should ever take.
_OSCRUN_POLL_ATTEMPTS = const(100)
_OSCRUN_POLL_INTERVAL = 0.001
# Waiting out a seconds=59 rollover before a read-modify-write of a ticking register: poll in
# 10 ms steps for up to 1.2 s (a full second plus margin).
_CARRY_POLL_ATTEMPTS = const(120)
_CARRY_POLL_INTERVAL = 0.01

_DAYS_IN_MONTH = (31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31)


class AlarmMatch:
    """Which fields an alarm compares against the current time (ALMxMSK, Table 5-5).

    Each is a level condition: the alarm's flag is set as soon as the match begins and is set
    again if cleared while the match still holds. So `HOURS` matches from hh:00:00 through
    hh:59:59, `WEEKDAY` and `DATE` match for that entire day, and so on.
    """

    SECONDS = 0
    """Seconds match: once a minute, at the given second (for one second)."""
    MINUTES = 1
    """Minutes match: once an hour, for the given whole minute."""
    HOURS = 2
    """Hours match: once a day, for the given whole hour."""
    WEEKDAY = 3
    """Day-of-week match: once a week, for the given whole day."""
    DATE = 4
    """Day-of-month match: once a month, for the given whole day."""
    ALL = 7
    """Seconds, minutes, hours, day of week, date, and month all match: once a year."""


_ALARM_MATCHES = (
    AlarmMatch.SECONDS,
    AlarmMatch.MINUTES,
    AlarmMatch.HOURS,
    AlarmMatch.WEEKDAY,
    AlarmMatch.DATE,
    AlarmMatch.ALL,
)


class SquareWave:
    """Square wave output frequencies on MFP (SQWFS, Register 5-14), or `DISABLED`.

    All but `HZ_32768` are affected by digital trimming. While `MCP7940M.coarse_trim` is on,
    the output is a trimmed 64 Hz signal regardless of this setting.
    """

    DISABLED = -1
    HZ_1 = 0
    HZ_4096 = 1
    HZ_8192 = 2
    HZ_32768 = 3


class MFPMode:
    """What the multifunction pin is currently doing (Table 5-7). See `MCP7940M.mfp_mode`."""

    GENERAL_PURPOSE_OUTPUT = 0
    ALARM_INTERRUPT = 1
    SQUARE_WAVE = 2


def _bcd2bin(value: int) -> int:
    return (value >> 4) * 10 + (value & 0x0F)


def _bin2bcd(value: int) -> int:
    return ((value // 10) << 4) | (value % 10)


def _is_leap_year(year: int) -> bool:
    return year % 4 == 0 and (year % 100 != 0 or year % 400 == 0)


def _days_in_month(year: int, month: int) -> int:
    if month == _FEBRUARY and _is_leap_year(year):
        return 29
    return _DAYS_IN_MONTH[month - 1]


def _day_of_year(year: int, month: int, mday: int) -> int:
    if not 1 <= month <= _MONTHS:
        return -1
    return sum(_days_in_month(year, m) for m in range(1, month)) + mday


def _decode_hour(register: int) -> int:
    """Decode an hours register in either 12- or 24-hour format to 0-23."""
    if register & _HOUR_12H:
        hour = _bcd2bin(register & _HOUR_12H_VALUE_MASK) % _HOURS_PER_HALF_DAY
        return hour + _HOURS_PER_HALF_DAY if register & _HOUR_PM else hour
    return _bcd2bin(register & _HOUR_24H_VALUE_MASK)


def _encode_hour(hour: int, *, twelve_hour: bool) -> int:
    """Encode 0-23 into an hours register in the requested format."""
    if not twelve_hour:
        return _bin2bcd(hour)
    pm = _HOUR_PM if hour >= _HOURS_PER_HALF_DAY else 0
    return _HOUR_12H | pm | _bin2bcd(hour % _HOURS_PER_HALF_DAY or _HOURS_PER_HALF_DAY)


def _check_range(name: str, value: int, low: int, high: int) -> None:
    if not low <= value <= high:
        msg = f"{name} must be in {low}..{high}, got {value}"
        raise ValueError(msg)


def _validate_time_of_day(value: "struct_time") -> None:
    _check_range("tm_hour", value.tm_hour, 0, _MAX_HOUR)
    _check_range("tm_min", value.tm_min, 0, _MAX_MINUTE)
    _check_range("tm_sec", value.tm_sec, 0, _MAX_SECOND)
    _check_range("tm_wday", value.tm_wday, 0, _MAX_WDAY)
    _check_range("tm_mon", value.tm_mon, 1, _MONTHS)


def _validate_datetime(value: "struct_time") -> None:
    _check_range("tm_year", value.tm_year, _YEAR_BASE, _YEAR_MAX)
    _validate_time_of_day(value)
    _check_range("tm_mday", value.tm_mday, 1, _days_in_month(value.tm_year, value.tm_mon))


def _validate_alarm_time(value: "struct_time") -> None:
    _validate_time_of_day(value)
    # Alarms have no year field: allow Feb 29 by checking against a leap year.
    _check_range("tm_mday", value.tm_mday, 1, _days_in_month(_YEAR_BASE, value.tm_mon))


def calibration_from_drift(seconds_gained: float, elapsed_seconds: float) -> int:
    """Compute a `MCP7940M.calibration` value from observed drift (section 5.6.1.2).

    Load the clock from an accurate reference with `calibration` at 0, let it run for a while
    (longer is more accurate; avoid large temperature swings), then compare against the
    reference again.

    On CircuitPython, floats carry roughly 22 bits of mantissa (30-bit object
    representation), so inputs are quantized to about 0.5 ppm before this runs and the result
    can land one step (about 1 ppm) away from the exact value. Run it on a host with full
    double precision when that step matters.

    :param seconds_gained: How many seconds the clock gained over the period. Negative if it
        lost time.
    :param elapsed_seconds: The length of the observation period in seconds, per the reference.
    :returns: The value to assign to `calibration`, in -127..127.
    :raises ValueError: If the drift is too large for the trim range (about +/-129 ppm).
    """
    if elapsed_seconds <= 0:
        msg = f"elapsed_seconds must be positive, got {elapsed_seconds}"
        raise ValueError(msg)
    ppm = seconds_gained / elapsed_seconds * 1_000_000
    # Equation 5-4. A clock that gained time is fast and needs clocks subtracted (negative).
    trim = -round(ppm * 32768 * 60 / (1_000_000 * 2))
    _check_range("computed calibration", trim, -_MAX_TRIM, _MAX_TRIM)
    return trim


def calibration_from_frequency(ideal_hz: float, measured_hz: float) -> int:
    """Compute a `MCP7940M.calibration` value from a measured MFP frequency (section 5.6.1.1).

    With `calibration` at 0, enable a trimmed square wave (`SquareWave.HZ_1`, `HZ_4096` or
    `HZ_8192`; `HZ_32768` bypasses trimming) and measure it with a calibrated frequency
    counter.

    On CircuitPython, floats carry roughly 22 bits of mantissa (30-bit object
    representation), so inputs are quantized to about 0.5 ppm before this runs and the result
    can land one step (about 1 ppm) away from the exact value. Run it on a host with full
    double precision when that step matters.

    :param ideal_hz: The nominal frequency selected, e.g. ``4096``.
    :param measured_hz: The frequency actually measured on MFP.
    :returns: The value to assign to `calibration`, in -127..127.
    :raises ValueError: If the error is too large for the trim range (about +/-129 ppm).
    """
    if ideal_hz <= 0:
        msg = f"ideal_hz must be positive, got {ideal_hz}"
        raise ValueError(msg)
    # Equation 5-2. A positive result means the oscillator is slow and needs clocks added.
    trim = round((ideal_hz - measured_hz) * (32768 / ideal_hz) * 60 / 2)
    _check_range("computed calibration", trim, -_MAX_TRIM, _MAX_TRIM)
    return trim


class I2CBus:
    """Register-level access to the device over I2C.

    Talks to `busio.I2C` directly rather than through `adafruit_bus_device.I2CDevice`, for the
    same reason as the sibling circuitpython-adxl36x driver: subclassing `I2CDevice` broke bus
    locking on real CircuitPython hardware, and `busio.I2C`'s own methods need no wrapper.
    """

    def __init__(self, i2c_bus: "I2C", address: int) -> None:
        self._i2c = i2c_bus
        self._address = address

    def _lock(self) -> None:
        while not self._i2c.try_lock():
            pass

    def read_into(self, register: int, buffer: bytearray) -> None:
        """Sequentially read ``len(buffer)`` bytes starting at ``register``."""
        self._lock()
        try:
            self._i2c.writeto_then_readfrom(self._address, bytes((register,)), buffer)
        finally:
            self._i2c.unlock()

    def write(self, register: int, data: "bytes | bytearray") -> None:
        """Sequentially write ``data`` starting at ``register``."""
        self._lock()
        try:
            self._i2c.writeto(self._address, bytes((register,)) + bytes(data))
        finally:
            self._i2c.unlock()


def _slice_indices(key: slice, length: int) -> "list[int]":
    """Expand a slice to explicit indices without `slice.indices()`, which not every
    CircuitPython build provides.
    """
    step = 1 if key.step is None else key.step
    if step == 0:
        msg = "slice step cannot be zero"
        raise ValueError(msg)
    lower, upper = (0, length) if step > 0 else (-1, length - 1)

    def clamp(value: "int | None", default: int) -> int:
        if value is None:
            return default
        if value < 0:
            value += length
        return max(lower, min(upper, value))

    start = clamp(key.start, lower if step > 0 else upper)
    stop = clamp(key.stop, upper if step > 0 else lower)
    return list(range(start, stop, step))


class SRAM:
    """The 64 bytes of general-purpose SRAM at 0x20-0x5F, indexable like a `bytearray`.

    ``rtc.sram[0]`` reads one byte, ``rtc.sram[:]`` reads all 64, and slice assignment writes
    (the replacement must be the same length - the SRAM can't resize). Contiguous slices
    transfer in a single I2C transaction.

    Contents are lost on power-on reset (the SRAM is not initialized by POR), except on an
    MCP7940N with a backup supply present and `MCP7940N.battery_backup_enabled` set.
    """

    def __init__(self, bus: I2CBus) -> None:
        self._bus = bus

    def __len__(self) -> int:
        return _SRAM_SIZE

    def _index(self, index: int) -> int:
        if index < 0:
            index += _SRAM_SIZE
        if not 0 <= index < _SRAM_SIZE:
            msg = "SRAM index out of range"
            raise IndexError(msg)
        return index

    def _read_span(self, first: int, last: int) -> bytearray:
        buffer = bytearray(last - first + 1)
        self._bus.read_into(_SRAM_START + first, buffer)
        return buffer

    # Keys are tested with isinstance(key, int) rather than isinstance(key, slice): not every
    # CircuitPython build exposes the `slice` type as a builtin name.

    def __getitem__(self, key: "int | slice") -> "int | bytearray":
        if isinstance(key, int):
            index = self._index(key)
            return self._read_span(index, index)[0]
        indices = _slice_indices(key, _SRAM_SIZE)
        if not indices:
            return bytearray()
        first, last = min(indices), max(indices)
        span = self._read_span(first, last)
        return bytearray(span[i - first] for i in indices)

    def __setitem__(self, key: "int | slice", value: "int | bytes | bytearray") -> None:
        if isinstance(key, int):
            if not isinstance(value, int):
                msg = "SRAM item assignment requires an int"
                raise TypeError(msg)
            _check_range("SRAM byte", value, 0, 0xFF)
            self._bus.write(_SRAM_START + self._index(key), bytes((value,)))
            return
        if isinstance(value, int):
            msg = "SRAM slice assignment requires a bytes-like value"
            raise TypeError(msg)
        indices = _slice_indices(key, _SRAM_SIZE)
        data = bytes(value)
        if len(data) != len(indices):
            msg = f"SRAM slice assignment needs exactly {len(indices)} bytes, got {len(data)}"
            raise ValueError(msg)
        if not indices:
            return
        first, last = min(indices), max(indices)
        if len(indices) == last - first + 1:
            # Contiguous: one sequential write, in ascending address order. (Reversed by index
            # rather than data[::-1], since extended slicing isn't on every CircuitPython build.)
            count = len(data)
            ordered = data if indices[0] == first else bytes(data[count - 1 - i] for i in range(count))
            self._bus.write(_SRAM_START + first, ordered)
            return
        span = self._read_span(first, last)
        for i, byte in zip(indices, data):  # noqa: B905 - CircuitPython's zip() lacks strict=
            span[i - first] = byte
        self._bus.write(_SRAM_START + first, span)


class MCP7940M:
    """Driver for the Microchip MCP7940M real-time clock/calendar.

    Also the base class for `MCP7940N`, which shares this register map and adds battery
    backup and power-fail time-stamps. The API follows the shape of Adafruit's RTC drivers
    (`adafruit_ds3231`, `adafruit_pcf8523`): a `datetime` property, `lost_power`, and
    ``alarmN`` / ``alarmN_interrupt`` / ``alarmN_status``. Alarms are numbered 0 and 1 to
    match the datasheet's ALM0/ALM1 rather than Adafruit's 1/2.

    An instance works as a time source for `rtc.set_time_source()`, though each
    `time.localtime()` call then costs an I2C read.

    The chip counts years as two BCD digits, so this driver supports 2000-2099. Time is always
    written in 24-hour format; registers already in 12-hour format (set by other software) are
    still decoded correctly.
    """

    def __init__(self, i2c_bus: "I2C", *, address: int = _DEFAULT_I2C_ADDRESS) -> None:
        """Construct a driver instance. Reads one register to confirm the chip responds, but
        writes nothing, so the running clock is never disturbed.

        :param i2c_bus: The I2C bus the device is connected to.
        :param address: The device's I2C address. The chip's address is fixed at
            :const:`0x6F`; this exists for address translators and test doubles.
        :raises ValueError: If no device acknowledges at ``address``.
        """
        self._bus = I2CBus(i2c_bus, address)
        try:
            self._read_u8(_REG_RTCWKDAY)
        except OSError as error:
            msg = f"No I2C device at address: 0x{address:02X}"
            raise ValueError(msg) from error
        self.sram = SRAM(self._bus)
        """The chip's 64 bytes of general-purpose SRAM. See `SRAM`."""

    # -- low-level bus access --

    def _read(self, register: int, count: int) -> bytearray:
        buffer = bytearray(count)
        self._bus.read_into(register, buffer)
        return buffer

    def _read_u8(self, register: int) -> int:
        return self._read(register, 1)[0]

    def _write_u8(self, register: int, value: int) -> None:
        self._bus.write(register, bytes((value & 0xFF,)))

    def _write_masked(self, register: int, value: int, mask: int) -> None:
        current = self._read_u8(register)
        self._write_u8(register, (current & ~mask) | (value & mask))

    def _read_bit(self, register: int, mask: int) -> bool:
        return bool(self._read_u8(register) & mask)

    def _write_bit(self, register: int, mask: int, *, value: bool) -> None:
        self._write_masked(register, mask if value else 0, mask)

    def _read_time_regs_clear_of_carry(self) -> bytearray:
        """Read RTCSEC..RTCWKDAY, first waiting out a seconds=59 moment.

        RTCSEC and RTCWKDAY tick, so a read-modify-write of either can race a rollover: write
        back a stale 59 just after a minute carry and the minute is counted twice; write back
        a stale weekday just after midnight and it is wrong for the rest of the week. Every
        carry happens on the 59 -> 00 seconds transition, so avoiding seconds=59 leaves close
        to a full second for the write to land.
        """
        for _ in range(_CARRY_POLL_ATTEMPTS):
            registers = self._read(_REG_RTCSEC, 4)
            if _bcd2bin(registers[0] & _SEC_MASK) != _MAX_SECOND:
                return registers
            time.sleep(_CARRY_POLL_INTERVAL)
        # Clock stopped at :59 (oscillator disabled): no carry can happen, safe to proceed.
        return self._read(_REG_RTCSEC, 4)

    def _rewrite_rtcwkday(self, *, set_bits: int = 0, clear_bits: int = 0) -> None:
        """Rewrite RTCWKDAY, preserving the weekday. Always clears PWRFAIL (hardware)."""
        current = self._read_time_regs_clear_of_carry()[_REG_RTCWKDAY]
        self._write_u8(_REG_RTCWKDAY, (current & ~clear_bits & ~_RTCWKDAY_PWRFAIL) | set_bits)

    def _wait_for_oscillator_stop(self) -> None:
        for _ in range(_OSCRUN_POLL_ATTEMPTS):
            if not self._read_bit(_REG_RTCWKDAY, _RTCWKDAY_OSCRUN):
                return
            time.sleep(_OSCRUN_POLL_INTERVAL)
        msg = "MCP7940 oscillator did not report stopped (OSCRUN stayed set)"
        raise RuntimeError(msg)

    # -- timekeeping --

    @property
    def datetime(self) -> "struct_time":
        """The current date and time as a `time.struct_time`.

        Read in a single transaction, which the chip buffers against rollover (section 5.3).
        ``tm_wday`` comes from the chip's weekday counter, which this driver stores as
        ``tm_wday + 1`` (1 = Monday); ``tm_isdst`` is always -1.

        Setting it follows the datasheet's procedure (section 5.3, note 2): stop the
        oscillator, wait for OSCRUN to clear, load the new time, then start the oscillator
        again (re-enabling `external_clock_input` instead if that mode was on). The weekday is
        taken from ``tm_wday`` as given, not computed from the date. On an `MCP7940N` this
        preserves `battery_backup_enabled` but clears `power_failed` and the power-fail
        time-stamps (a hardware side effect of writing RTCWKDAY).

        :raises ValueError: If the new value is outside 2000-2099 or not a real date and time.
        :raises RuntimeError: If the oscillator never reports stopped.
        """
        registers = self._read(_REG_RTCSEC, 7)
        year = _YEAR_BASE + _bcd2bin(registers[6])
        month = _bcd2bin(registers[5] & _MONTH_MASK)
        mday = _bcd2bin(registers[4] & _DATE_MASK)
        return time.struct_time(
            (
                year,
                month,
                mday,
                _decode_hour(registers[2]),
                _bcd2bin(registers[1] & _MIN_MASK),
                _bcd2bin(registers[0] & _SEC_MASK),
                ((registers[3] & _WKDAY_MASK) - 1) % 7,
                _day_of_year(year, month, mday),
                -1,
            ),
        )

    @datetime.setter
    def datetime(self, value: "struct_time") -> None:
        _validate_datetime(value)
        control = self._read_u8(_REG_CONTROL)
        external = bool(control & _CONTROL_EXTOSC)
        seconds = self._read_u8(_REG_RTCSEC)
        if seconds & _RTCSEC_ST:
            self._write_u8(_REG_RTCSEC, seconds & ~_RTCSEC_ST)
        if external:
            self._write_u8(_REG_CONTROL, control & ~_CONTROL_EXTOSC)
        self._wait_for_oscillator_stop()
        weekday_register = self._read_u8(_REG_RTCWKDAY)
        new_seconds = _bin2bcd(value.tm_sec)
        self._bus.write(
            _REG_RTCSEC,
            bytes(
                (
                    new_seconds,  # ST stays clear until the time is fully loaded
                    _bin2bcd(value.tm_min),
                    _bin2bcd(value.tm_hour),  # 12/24 bit clear: 24-hour format
                    (weekday_register & _RTCWKDAY_VBATEN) | (value.tm_wday + 1),
                    _bin2bcd(value.tm_mday),
                    _bin2bcd(value.tm_mon),
                    _bin2bcd(value.tm_year - _YEAR_BASE),
                ),
            ),
        )
        if external:
            self._write_u8(_REG_CONTROL, control)
        else:
            self._write_u8(_REG_RTCSEC, new_seconds | _RTCSEC_ST)

    @property
    def lost_power(self) -> bool:
        """True if the clock isn't counting because nothing has started it since power-on.

        The chip powers up with the oscillator disabled and the time reset (to 2001-01-01), so
        this is how to tell "the time is valid" from "the time needs setting". It reads True
        until the oscillator is enabled, which setting `datetime` does. Read-only: set
        `datetime` to clear it.

        This reflects whether the oscillator is *enabled*. See `oscillator_running` for
        whether it is actually oscillating (it takes a moment to start, and a failed crystal
        never does).
        """
        if self._read_bit(_REG_RTCSEC, _RTCSEC_ST):
            return False
        return not self._read_bit(_REG_CONTROL, _CONTROL_EXTOSC)

    @property
    def oscillator_enabled(self) -> bool:
        """The crystal oscillator enable (ST) bit.

        Setting `datetime` turns it on, so most code never needs this directly. Turning it off
        stops the clock.
        """
        return self._read_bit(_REG_RTCSEC, _RTCSEC_ST)

    @oscillator_enabled.setter
    def oscillator_enabled(self, value: bool) -> None:
        seconds = self._read_time_regs_clear_of_carry()[_REG_RTCSEC]
        if bool(seconds & _RTCSEC_ST) == value:
            return
        self._write_u8(_REG_RTCSEC, (seconds | _RTCSEC_ST) if value else (seconds & ~_RTCSEC_ST))

    @property
    def oscillator_running(self) -> bool:
        """Whether the oscillator is actually running (OSCRUN, read-only).

        Set automatically after 32 oscillator cycles; cleared if none are seen for TOSF
        (section 5.2.3). False with the oscillator enabled means it hasn't started yet (a
        crystal can take a while) or has failed.
        """
        return self._read_bit(_REG_RTCWKDAY, _RTCWKDAY_OSCRUN)

    @property
    def external_clock_input(self) -> bool:
        """Whether X1 is driven by an external 32.768 kHz clock (EXTOSC) instead of a crystal.

        With an external clock source, X2 should be left floating (section 5.2.2).
        """
        return self._read_bit(_REG_CONTROL, _CONTROL_EXTOSC)

    @external_clock_input.setter
    def external_clock_input(self, value: bool) -> None:
        self._write_bit(_REG_CONTROL, _CONTROL_EXTOSC, value=value)

    @property
    def is_leap_year(self) -> bool:
        """The chip's own leap-year flag for the current year (LPYR, read-only)."""
        return self._read_bit(_REG_RTCMTH, _RTCMTH_LPYR)

    # -- alarms --

    def _twelve_hour_mode(self) -> bool:
        return self._read_bit(_REG_RTCHOUR, _HOUR_12H)

    def _get_alarm(self, base: int) -> "tuple[struct_time, int]":
        registers = self._read(base, _ALM_BLOCK_SIZE)
        weekday_register = registers[_ALM_WKDAY_OFFSET]
        alarm_time = time.struct_time(
            (
                _YEAR_BASE,  # alarms have no year field
                _bcd2bin(registers[5] & _MONTH_MASK),
                _bcd2bin(registers[4] & _DATE_MASK),
                _decode_hour(registers[2]),
                _bcd2bin(registers[1] & _MIN_MASK),
                _bcd2bin(registers[0] & _SEC_MASK),
                ((weekday_register & _WKDAY_MASK) - 1) % 7,
                -1,
                -1,
            ),
        )
        return alarm_time, (weekday_register & _ALMWKDAY_MSK_MASK) >> _ALMWKDAY_MSK_SHIFT

    def _set_alarm(self, base: int, value: "tuple[struct_time, int]") -> None:
        alarm_time, match = value
        if match not in _ALARM_MATCHES:
            msg = f"match must be an AlarmMatch value, got {match}"
            raise ValueError(msg)
        _validate_alarm_time(alarm_time)
        # ALMPOL lives in ALM0WKDAY (ALM1WKDAY's copy is a read-only mirror): carry it over.
        polarity = self._read_u8(_REG_ALM0SEC + _ALM_WKDAY_OFFSET) & _ALMWKDAY_ALMPOL
        self._bus.write(
            base,
            bytes(
                (
                    _bin2bcd(alarm_time.tm_sec),
                    _bin2bcd(alarm_time.tm_min),
                    # Alarm hours follow RTCHOUR's 12/24 format (Register 5-10, note 1).
                    _encode_hour(alarm_time.tm_hour, twelve_hour=self._twelve_hour_mode()),
                    # Writing ALMxWKDAY also clears ALMxIF (section 5.4.1, step 4).
                    polarity | (match << _ALMWKDAY_MSK_SHIFT) | (alarm_time.tm_wday + 1),
                    _bin2bcd(alarm_time.tm_mday),
                    _bin2bcd(alarm_time.tm_mon),
                ),
            ),
        )

    def _clear_alarm_flag(self, base: int) -> None:
        # ALMxIF can't be written to 1 and any write to ALMxWKDAY clears it, so rewriting
        # the register with its own contents clears just the flag.
        register = base + _ALM_WKDAY_OFFSET
        self._write_u8(register, self._read_u8(register) & ~_ALMWKDAY_IF)

    @staticmethod
    def _check_status_write(value: bool) -> None:
        if value:
            msg = "alarm status can only be cleared (set to False); the chip sets it"
            raise ValueError(msg)

    @property
    def alarm0(self) -> "tuple[struct_time, int]":
        """Alarm 0 as a ``(struct_time, AlarmMatch)`` tuple.

        Only the fields the `AlarmMatch` compares matter, but every field is written, so all
        must be valid (``tm_year`` is ignored; the getter reports 2000). Setting it clears
        `alarm0_status`. It doesn't enable the alarm: set `alarm0_interrupt` for that.
        """
        return self._get_alarm(_REG_ALM0SEC)

    @alarm0.setter
    def alarm0(self, value: "tuple[struct_time, int]") -> None:
        self._set_alarm(_REG_ALM0SEC, value)

    @property
    def alarm0_interrupt(self) -> bool:
        """Whether alarm 0 is enabled (ALM0EN). Enabling either alarm switches MFP into
        alarm-interrupt mode unless a square wave is enabled (Table 5-7).
        """
        return self._read_bit(_REG_CONTROL, _CONTROL_ALM0EN)

    @alarm0_interrupt.setter
    def alarm0_interrupt(self, value: bool) -> None:
        self._write_bit(_REG_CONTROL, _CONTROL_ALM0EN, value=value)

    @property
    def alarm0_status(self) -> bool:
        """Alarm 0's interrupt flag (ALM0IF): True once it has matched. Assign False to clear
        it (the only value accepted). If the match still holds, the chip sets it again.
        """
        return self._read_bit(_REG_ALM0SEC + _ALM_WKDAY_OFFSET, _ALMWKDAY_IF)

    @alarm0_status.setter
    def alarm0_status(self, value: bool) -> None:
        self._check_status_write(value)
        self._clear_alarm_flag(_REG_ALM0SEC)

    @property
    def alarm1(self) -> "tuple[struct_time, int]":
        """Alarm 1 as a ``(struct_time, AlarmMatch)`` tuple. See `alarm0`."""
        return self._get_alarm(_REG_ALM1SEC)

    @alarm1.setter
    def alarm1(self, value: "tuple[struct_time, int]") -> None:
        self._set_alarm(_REG_ALM1SEC, value)

    @property
    def alarm1_interrupt(self) -> bool:
        """Whether alarm 1 is enabled (ALM1EN). See `alarm0_interrupt`."""
        return self._read_bit(_REG_CONTROL, _CONTROL_ALM1EN)

    @alarm1_interrupt.setter
    def alarm1_interrupt(self, value: bool) -> None:
        self._write_bit(_REG_CONTROL, _CONTROL_ALM1EN, value=value)

    @property
    def alarm1_status(self) -> bool:
        """Alarm 1's interrupt flag (ALM1IF). See `alarm0_status`."""
        return self._read_bit(_REG_ALM1SEC + _ALM_WKDAY_OFFSET, _ALMWKDAY_IF)

    @alarm1_status.setter
    def alarm1_status(self, value: bool) -> None:
        self._check_status_write(value)
        self._clear_alarm_flag(_REG_ALM1SEC)

    @property
    def alarm_polarity(self) -> bool:
        """MFP's asserted level in alarm-interrupt mode (ALMPOL): True = high, False = low.

        Shared by both alarms. With both enabled, True ORs the flags onto MFP; False asserts
        (low) only when *both* flags are set (Table 5-10). MFP is open-drain, so "high" needs
        a pull-up. Setting this rewrites ALM0WKDAY, which clears `alarm0_status`.
        """
        return self._read_bit(_REG_ALM0SEC + _ALM_WKDAY_OFFSET, _ALMWKDAY_ALMPOL)

    @alarm_polarity.setter
    def alarm_polarity(self, value: bool) -> None:
        self._write_bit(_REG_ALM0SEC + _ALM_WKDAY_OFFSET, _ALMWKDAY_ALMPOL, value=value)

    # -- multifunction pin --

    @property
    def mfp_mode(self) -> int:
        """What MFP is currently doing, as an `MFPMode` value (read-only, Table 5-7).

        Determined by the other settings: a square wave takes priority, then either alarm
        being enabled, otherwise MFP is a general-purpose output.
        """
        control = self._read_u8(_REG_CONTROL)
        if control & _CONTROL_SQWEN:
            return MFPMode.SQUARE_WAVE
        if control & (_CONTROL_ALM0EN | _CONTROL_ALM1EN):
            return MFPMode.ALARM_INTERRUPT
        return MFPMode.GENERAL_PURPOSE_OUTPUT

    @property
    def square_wave(self) -> int:
        """The square wave output on MFP, as a `SquareWave` value (`SquareWave.DISABLED` if
        off). Takes priority over alarm and general-purpose output while enabled.
        """
        control = self._read_u8(_REG_CONTROL)
        if not control & _CONTROL_SQWEN:
            return SquareWave.DISABLED
        return control & _CONTROL_SQWFS_MASK

    @square_wave.setter
    def square_wave(self, value: int) -> None:
        if value == SquareWave.DISABLED:
            self._write_bit(_REG_CONTROL, _CONTROL_SQWEN, value=False)
            return
        _check_range("square_wave", value, SquareWave.HZ_1, SquareWave.HZ_32768)
        self._write_masked(_REG_CONTROL, _CONTROL_SQWEN | value, _CONTROL_SQWEN | _CONTROL_SQWFS_MASK)

    @property
    def general_purpose_output(self) -> bool:
        """MFP's level in general-purpose output mode (OUT): True = high (released; MFP is
        open-drain), False = low. Only drives the pin while `mfp_mode` is
        `MFPMode.GENERAL_PURPOSE_OUTPUT`.
        """
        return self._read_bit(_REG_CONTROL, _CONTROL_OUT)

    @general_purpose_output.setter
    def general_purpose_output(self, value: bool) -> None:
        self._write_bit(_REG_CONTROL, _CONTROL_OUT, value=value)

    # -- digital trimming --

    @property
    def calibration(self) -> int:
        """Digital trim, -127..127 (OSCTRIM, section 5.6). 0 disables trimming.

        Positive values add clocks to correct a clock that runs slow; negative values subtract
        clocks to correct one that runs fast. Each step adds or subtracts two 32.768 kHz
        cycles once a minute, about 1.017 ppm (with `coarse_trim` off). See
        `calibration_from_drift()` and `calibration_from_frequency()` to compute a value.
        """
        register = self._read_u8(_REG_OSCTRIM)
        magnitude = register & _OSCTRIM_VALUE_MASK
        return magnitude if register & _OSCTRIM_SIGN else -magnitude

    @calibration.setter
    def calibration(self, value: int) -> None:
        _check_range("calibration", value, -_MAX_TRIM, _MAX_TRIM)
        self._write_u8(_REG_OSCTRIM, (_OSCTRIM_SIGN | value) if value > 0 else -value)

    @property
    def coarse_trim(self) -> bool:
        """Coarse trim mode (CRSTRIM, section 5.6.2): applies `calibration` 128 times per
        second instead of once a minute, and outputs a trimmed 64 Hz square wave on MFP if
        `square_wave` is enabled. A calibration aid: the datasheet warns that leaving it on
        will likely make the time inaccurate.
        """
        return self._read_bit(_REG_CONTROL, _CONTROL_CRSTRIM)

    @coarse_trim.setter
    def coarse_trim(self, value: bool) -> None:
        self._write_bit(_REG_CONTROL, _CONTROL_CRSTRIM, value=value)


class MCP7940N(MCP7940M):
    """Driver for the Microchip MCP7940N real-time clock/calendar.

    Everything in `MCP7940M`, plus the VBAT backup supply and power-fail time-stamps
    (section 5.7).
    """

    @property
    def battery_backup_enabled(self) -> bool:
        """Whether the VBAT backup supply input is enabled (VBATEN).

        Off at power-on. While enabled and a backup supply is present, the chip switches to
        VBAT when VCC falls below VTRIP, keeping time, alarms, the alarm output, trimming,
        registers and SRAM. I2C, the square wave and general-purpose output are unavailable
        on backup power. Setting this rewrites RTCWKDAY, which clears `power_failed` and the
        time-stamps.
        """
        return self._read_bit(_REG_RTCWKDAY, _RTCWKDAY_VBATEN)

    @battery_backup_enabled.setter
    def battery_backup_enabled(self, value: bool) -> None:
        if value:
            self._rewrite_rtcwkday(set_bits=_RTCWKDAY_VBATEN)
        else:
            self._rewrite_rtcwkday(clear_bits=_RTCWKDAY_VBATEN)

    @property
    def power_failed(self) -> bool:
        """True if primary power was lost while on backup power and the time-stamps were
        loaded (PWRFAIL).

        Assign False to clear it (the only value accepted), which also zeroes the time-stamps
        and re-arms them for the next power failure: new time-stamps are only logged while
        it's clear.
        """
        return self._read_bit(_REG_RTCWKDAY, _RTCWKDAY_PWRFAIL)

    @power_failed.setter
    def power_failed(self, value: bool) -> None:
        if value:
            msg = "power_failed can only be cleared (set to False); the chip sets it"
            raise ValueError(msg)
        self._rewrite_rtcwkday()

    def _read_timestamp(self, base: int) -> "struct_time | None":
        if not self.power_failed:
            return None
        registers = self._read(base, 4)
        month = _bcd2bin(registers[3] & _MONTH_MASK)
        mday = _bcd2bin(registers[2] & _DATE_MASK)
        hour = _decode_hour(registers[1])
        minute = _bcd2bin(registers[0] & _MIN_MASK)
        # The time-stamps have no year: assume the most recent one not in the future.
        now = self.datetime
        year = now.tm_year
        if (month, mday, hour, minute) > (now.tm_mon, now.tm_mday, now.tm_hour, now.tm_min):
            year -= 1
        return time.struct_time(
            (
                year,
                month,
                mday,
                hour,
                minute,
                0,  # the time-stamps have no seconds field
                ((registers[3] >> _PWRMTH_WKDAY_SHIFT) - 1) % 7,
                _day_of_year(year, month, mday),
                -1,
            ),
        )

    @property
    def power_down_time(self) -> "struct_time | None":
        """When primary power was lost, or None if `power_failed` is clear (read-only).

        Minute resolution: ``tm_sec`` is always 0. The chip doesn't record the year, so it's
        inferred as the most recent year that doesn't put the time-stamp in the future.
        """
        return self._read_timestamp(_REG_PWRDNMIN)

    @property
    def power_up_time(self) -> "struct_time | None":
        """When primary power was restored, or None if `power_failed` is clear (read-only).
        See `power_down_time`.
        """
        return self._read_timestamp(_REG_PWRUPMIN)
