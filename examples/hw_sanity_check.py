"""Run the non-interactive hardware checks against a real MCP7940M or MCP7940N.

Edit the I2C construction and the class below to match your wiring and chip. See
`hw_checks.py` for what each check verifies. The clock is overwritten during the run and
restored afterward if it held a valid time.
"""

import board
from hw_checks import run_all

from mcp7940 import MCP7940M  # or MCP7940N

i2c = board.I2C()  # or busio.I2C(board.SCL, board.SDA) with your own pins
rtc = MCP7940M(i2c)

run_all(rtc)
