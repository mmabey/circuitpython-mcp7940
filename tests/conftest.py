"""A register-level fake MCP7940M/MCP7940N standing in for real hardware in host-side tests.

Models the datasheet behaviors the driver depends on (DS20005010J / DS20002292C):

- sequential reads/writes with the address pointer rolling over within each block
  (0x1F -> 0x00, 0x5F -> 0x20), and a NACK (OSError) for addresses at or past 0x60;
- read-only bits (OSCRUN, LPYR, the ALMxHOUR 12/24 mirror, ALM1WKDAY's ALMPOL mirror);
- write side effects: any RTCWKDAY write clears PWRFAIL and the time-stamps, any ALMxWKDAY
  write clears that alarm's flag;
- OSCRUN tracking ST/EXTOSC after a configurable number of reads, so polling is exercised;
- MCP7940M lacking VBATEN/PWRFAIL and the time-stamp registers;
- a `tick()` that advances the calendar like the real counters.
"""

from typing import TYPE_CHECKING, cast

import pytest

from mcp7940 import MCP7940M, MCP7940N

if TYPE_CHECKING:
    from busio import I2C

_ADDRESS = 0x6F
_RTCC_END = 0x20
_SRAM_END = 0x60
_READ_ONLY_ZERO = (0x09, 0x10, 0x17)

_POR = {
    0x03: 0x01,  # RTCWKDAY: weekday 1
    0x04: 0x01,  # RTCDATE: 1
    0x05: 0x01,  # RTCMTH: January
    0x06: 0x01,  # RTCYEAR: 01
    0x07: 0x80,  # CONTROL: OUT=1
    0x0D: 0x01,
    0x0E: 0x01,
    0x0F: 0x01,
    0x14: 0x01,
    0x15: 0x01,
    0x16: 0x01,
}


def _bcd(value: int) -> int:
    return ((value // 10) << 4) | (value % 10)


def _unbcd(value: int) -> int:
    return (value >> 4) * 10 + (value & 0x0F)


def _days_in_month(year: int, month: int) -> int:
    if month == 2:
        return 29 if year % 4 == 0 else 28
    return 30 if month in {4, 6, 9, 11} else 31


class FakeMCP7940:
    """Duck-typed stand-in for `busio.I2C` with one MCP7940 attached."""

    def __init__(self, *, variant: str = "N", present: bool = True) -> None:
        self.variant = variant
        self.present = present
        self.registers = bytearray(_SRAM_END)
        for register, value in _POR.items():
            self.registers[register] = value
        # SRAM isn't initialized by POR: fill with a recognizable pattern.
        for i in range(_RTCC_END, _SRAM_END):
            self.registers[i] = 0xA5
        self.transactions: list[tuple[str, int, bytes]] = []
        #: Reads that must happen before OSCRUN follows a change to ST/EXTOSC.
        self.oscrun_lag = 0
        #: If True, OSCRUN never clears (a stuck chip, for timeout tests).
        self.oscrun_stuck = False
        #: Called with the start register before every read (lets tests tick mid-operation).
        self.before_read: list = []
        self._lag_remaining = 0
        self.lock_attempts = 0

    # -- busio.I2C surface --

    def try_lock(self) -> bool:
        self.lock_attempts += 1
        return True

    def unlock(self) -> None:
        pass

    def _check(self, address: int) -> None:
        if address != _ADDRESS or not self.present:
            msg = "No such device"
            raise OSError(19, msg)

    def writeto(self, address: int, buffer: bytes) -> None:
        self._check(address)
        data = bytes(buffer)
        register, payload = data[0], data[1:]
        self.transactions.append(("write", register, payload))
        pointer = register
        for byte in payload:
            self._write_register(pointer, byte)
            pointer = self._advance(pointer)

    def writeto_then_readfrom(self, address: int, out_buffer: bytes, in_buffer: bytearray) -> None:
        self._check(address)
        register = out_buffer[0]
        for hook in self.before_read:
            hook(register)
        self._update_oscrun()
        pointer = register
        for i in range(len(in_buffer)):
            in_buffer[i] = self._read_register(pointer)
            pointer = self._advance(pointer)
        self.transactions.append(("read", register, bytes(in_buffer)))

    # -- device model --

    @staticmethod
    def _advance(pointer: int) -> int:
        if pointer >= _SRAM_END:
            msg = "address out of range: NACK"
            raise OSError(5, msg)
        if pointer == _RTCC_END - 1:
            return 0x00
        if pointer == _SRAM_END - 1:
            return _RTCC_END
        return pointer + 1

    def _oscillator_enabled(self) -> bool:
        return bool(self.registers[0x00] & 0x80 or self.registers[0x07] & 0x08)

    def _update_oscrun(self) -> None:
        running = bool(self.registers[0x03] & 0x20)
        target = self._oscillator_enabled()
        if running == target or (running and self.oscrun_stuck):
            return
        if self._lag_remaining > 0:
            self._lag_remaining -= 1
            return
        self.registers[0x03] = (self.registers[0x03] & ~0x20) | (0x20 if target else 0)

    def _read_register(self, register: int) -> int:
        if register >= _SRAM_END:
            msg = "address out of range: NACK"
            raise OSError(5, msg)
        value = self.registers[register]
        if register in {0x0C, 0x13}:  # ALMxHOUR 12/24 mirrors RTCHOUR
            value = (value & ~0x40) | (self.registers[0x02] & 0x40)
        elif register == 0x14:  # ALM1WKDAY ALMPOL mirrors ALM0WKDAY
            value = (value & ~0x80) | (self.registers[0x0D] & 0x80)
        return value

    def _write_register(self, register: int, value: int) -> None:
        if register >= _SRAM_END:
            msg = "address out of range: NACK"
            raise OSError(5, msg)
        if register in _READ_ONLY_ZERO:
            return
        if self.variant == "M" and 0x18 <= register < _RTCC_END:
            return  # reserved on the MCP7940M
        before = self._oscillator_enabled()
        self.registers[register] = self._apply_write_rules(register, value)
        if self._oscillator_enabled() != before:
            self._lag_remaining = self.oscrun_lag

    def _apply_write_rules(self, register: int, value: int) -> int:
        """Return what actually lands in ``register`` when ``value`` is written to it."""
        if register == 0x03:
            # OSCRUN read-only; PWRFAIL can't be set and any write clears it + time-stamps.
            writable = 0x0F if self.variant == "N" else 0x07
            for stamp in range(0x18, _RTCC_END):
                self.registers[stamp] = 0
            return (self.registers[0x03] & 0x20) | (value & writable)
        if register == 0x05:
            return (self.registers[0x05] & 0x20) | (value & 0x1F)  # LPYR read-only
        if register in {0x0C, 0x13}:
            return value & ~0x40  # 12/24 is a read-only mirror
        if register == 0x0D:
            return value & ~0x08  # writing ALMxWKDAY always clears ALMxIF
        if register == 0x14:
            return value & ~0x08 & ~0x80  # ...and ALMPOL is read-only in ALM1WKDAY
        return value

    # -- test helpers --

    def set_flag(self, register: int, mask: int) -> None:
        """Set a hardware-owned flag (e.g. ALMxIF, PWRFAIL) as the chip itself would."""
        self.registers[register] |= mask

    def tick(self, seconds: int = 1) -> None:
        """Advance the calendar like the real counters (24-hour mode only)."""
        regs = self.registers
        for _ in range(seconds):
            sec = _unbcd(regs[0] & 0x7F) + 1
            regs[0] = (regs[0] & 0x80) | _bcd(sec % 60)
            if sec < 60:
                continue
            minute = _unbcd(regs[1] & 0x7F) + 1
            regs[1] = _bcd(minute % 60)
            if minute < 60:
                continue
            hour = _unbcd(regs[2] & 0x3F) + 1
            regs[2] = (regs[2] & 0x40) | _bcd(hour % 24)
            if hour < 24:
                continue
            weekday = regs[3] & 0x07
            regs[3] = (regs[3] & ~0x07) | (weekday % 7 + 1)
            year = 2000 + _unbcd(regs[6])
            month = _unbcd(regs[5] & 0x1F)
            day = _unbcd(regs[4] & 0x3F) + 1
            if day <= _days_in_month(year, month):
                regs[4] = _bcd(day)
                continue
            regs[4] = 0x01
            month += 1
            if month <= 12:
                regs[5] = (regs[5] & 0x20) | _bcd(month)
                continue
            regs[5] = (regs[5] & 0x20) | 0x01
            regs[6] = _bcd((year + 1 - 2000) % 100)

    def writes(self) -> list[tuple[int, bytes]]:
        return [(register, data) for kind, register, data in self.transactions if kind == "write"]


@pytest.fixture
def fake_n() -> FakeMCP7940:
    return FakeMCP7940(variant="N")


@pytest.fixture
def fake_m() -> FakeMCP7940:
    return FakeMCP7940(variant="M")


@pytest.fixture
def rtc_n(fake_n: FakeMCP7940) -> MCP7940N:
    return MCP7940N(cast("I2C", fake_n))


@pytest.fixture
def rtc_m(fake_m: FakeMCP7940) -> MCP7940M:
    return MCP7940M(cast("I2C", fake_m))
