"""Attended rev.1 cold-start firmware. Host-only tests, no connected DUT."""
import pytest
from modules.native import verify_case


@pytest.mark.case_name("Q10 cold start and automatic divider restart")
@pytest.mark.parametrize("case", ["cold_boot", "order", "range", "restart"])
def test_cold_start(start_native, case):
    verify_case(start_native, case)


@pytest.mark.case_name("Inhibit on residual voltage, monitor faults or missing interlocks")
@pytest.mark.parametrize("case", ["residual", "negative", "spi", "tracking", "inhibit", "missing_off"])
def test_start_conditions(start_native, case):
    verify_case(start_native, case)


@pytest.mark.case_name("Stop on OFF, monitor fault, PD loss or I2C failure")
@pytest.mark.parametrize("case", ["button", "faults", "cancel_queue", "bus", "off_bus"])
def test_start_abort(start_native, case):
    verify_case(start_native, case)


@pytest.mark.case_name("Read signed VBUS directly and reject unavailable monitor")
def test_start_vbus(monitor_native):
    verify_case(monitor_native, "start_vbus")
