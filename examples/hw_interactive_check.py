"""Run the MFP pin checks (square wave, general-purpose output, alarm interrupt) against a
real MCP7940M or MCP7940N.

Unlike `hw_sanity_check.py`, this needs MFP wired to a GPIO. MFP is open-drain, so the pin
needs a pull-up: this enables the MCU's internal one, which is enough for these slow signals.
Edit the pin and class below to match your wiring and chip.
"""

import board
import digitalio
from hw_checks import run_interactive

from mcp7940 import MCP7940M  # or MCP7940N

i2c = board.I2C()
rtc = MCP7940M(i2c)

mfp = digitalio.DigitalInOut(board.D5)  # edit to match your MFP wiring
mfp.switch_to_input(pull=digitalio.Pull.UP)

run_interactive(rtc, mfp)
