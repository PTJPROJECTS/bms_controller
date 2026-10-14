"""
Automated fault-injection regression tests for the STM32 BMS controller.

The firmware accepts serial commands (see 'help' on the console). These tests
inject voltages / temperatures, wait for the BMS to react, and check the
state, flags and contactor in the status line - the same idea as a HIL
(hardware-in-the-loop) regression suite.

Setup:
    pip install -r tests/requirements.txt
    Close Tera Term (only one program can open the COM port).
    pytest tests/ -v --port COM3

Each test leaves the BMS clean: injection off + faults reset.
"""

import re
import time

import pytest
import serial

STATUS_RE = re.compile(
    r"Cell 1 Voltage: (?P<mv>\d+) mV.*?"
    r"Cell 1 Temperature: (?P<temp>SENSOR FAULT|-?\d+\.\d C).*?"
    r"State: (?P<state>\w+) \| Flags: 0x(?P<flags>[0-9A-F]{4}) \| "
    r"Contactor: (?P<contactor>OPEN|CLOSED)"
)

# Flag bits - must match main.c and can/bms_controller.dbc
FAULT_CELL_OV = 0x0001
FAULT_CELL_UV = 0x0002
FAULT_CELL_OT = 0x0004
FAULT_TEMP_SENSOR = 0x0008
WARN_CELL_HIGH_TEMP = 0x0100
WARN_CELL_LOW_TEMP = 0x0200

# Debounce is 500 ms; give the BMS a comfortable margin to react.
SETTLE_S = 1.5


class Bms:
    """Tiny driver for the BMS serial console."""

    def __init__(self, port, baud=115200):
        self.ser = serial.Serial(port, baud, timeout=0.2)
        time.sleep(0.3)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def command(self, text, expect="OK"):
        """Send one command and return its OK/ERR reply line."""
        self.ser.reset_input_buffer()
        self.ser.write((text + "\r").encode())
        deadline = time.time() + 2.0
        while time.time() < deadline:
            line = self.ser.readline().decode(errors="replace").strip()
            if line.startswith(("OK", "ERR")):
                assert line.startswith(expect), f"'{text}' -> {line}"
                return line
        raise AssertionError(f"No reply to '{text}'")

    def status(self):
        """Ask for a status line and parse it into a dict."""
        self.ser.reset_input_buffer()
        self.ser.write(b"status\r")
        deadline = time.time() + 2.0
        while time.time() < deadline:
            line = self.ser.readline().decode(errors="replace")
            match = STATUS_RE.search(line)
            if match:
                result = match.groupdict()
                result["flags"] = int(result["flags"], 16)
                return result
        raise AssertionError("No status line received")

    def clean(self):
        """Stop injecting and clear latched faults -> back to NORMAL."""
        self.command("inj off")
        self.command("inj v 3700")   # healthy mid-SOC cell
        self.command("inj t 25")     # room temperature
        time.sleep(SETTLE_S)
        self.command("reset")
        time.sleep(0.5)


@pytest.fixture
def bms(request):
    port = request.config.getoption("--port")
    device = Bms(port)
    device.clean()
    yield device
    device.clean()
    device.command("inj off")
    device.close()


# --------------------------------------------------------------------------
# Tests
# --------------------------------------------------------------------------

def test_healthy_cell_is_normal(bms):
    s = bms.status()
    assert s["state"] == "NORMAL"
    assert s["flags"] == 0
    assert s["contactor"] == "CLOSED"


def test_over_voltage_trips_fault_and_opens_contactor(bms):
    bms.command("inj v 4300")
    time.sleep(SETTLE_S)
    s = bms.status()
    assert s["state"] == "FAULT"
    assert s["flags"] & FAULT_CELL_OV
    assert s["contactor"] == "OPEN"


def test_under_voltage_trips_fault(bms):
    bms.command("inj v 2400")
    time.sleep(SETTLE_S)
    s = bms.status()
    assert s["state"] == "FAULT"
    assert s["flags"] & FAULT_CELL_UV


def test_short_glitch_is_filtered_by_debounce(bms):
    # 200 ms over-voltage is shorter than the 500 ms debounce -> no fault
    bms.command("inj v 4300")
    time.sleep(0.2)
    bms.command("inj v 3700")
    time.sleep(SETTLE_S)
    assert bms.status()["state"] == "NORMAL"


def test_fault_stays_latched_after_recovery(bms):
    bms.command("inj v 4300")
    time.sleep(SETTLE_S)
    bms.command("inj v 3700")          # cause removed...
    time.sleep(SETTLE_S)
    assert bms.status()["state"] == "FAULT"   # ...but fault is latched


def test_reset_refused_while_fault_present(bms):
    bms.command("inj v 4300")
    time.sleep(SETTLE_S)
    bms.command("reset")
    time.sleep(0.5)
    assert bms.status()["state"] == "FAULT"


def test_reset_accepted_after_recovery(bms):
    bms.command("inj v 4300")
    time.sleep(SETTLE_S)
    bms.command("inj v 3700")
    time.sleep(SETTLE_S)
    bms.command("reset")
    time.sleep(0.5)
    assert bms.status()["state"] == "NORMAL"


def test_high_temperature_is_warning_not_fault(bms):
    bms.command("inj t 50")
    time.sleep(SETTLE_S)
    s = bms.status()
    assert s["state"] == "WARNING"
    assert s["flags"] & WARN_CELL_HIGH_TEMP
    assert s["contactor"] == "CLOSED"   # warning = derate, keep running


def test_thermal_runaway_risk_trips_fault(bms):
    bms.command("inj t 65")
    time.sleep(SETTLE_S)
    s = bms.status()
    assert s["state"] == "FAULT"
    assert s["flags"] & FAULT_CELL_OT
    assert s["contactor"] == "OPEN"


def test_low_temperature_warning(bms):
    bms.command("inj t -5")
    time.sleep(SETTLE_S)
    s = bms.status()
    assert s["state"] == "WARNING"
    assert s["flags"] & WARN_CELL_LOW_TEMP


def test_open_temperature_sensor_trips_fault(bms):
    bms.command("inj t open")
    time.sleep(SETTLE_S)
    s = bms.status()
    assert s["state"] == "FAULT"
    assert s["flags"] & FAULT_TEMP_SENSOR
    assert s["temp"] == "SENSOR FAULT"


def test_invalid_command_is_rejected(bms):
    bms.command("inj v 99999", expect="ERR")
    bms.command("fly to mars", expect="ERR")
