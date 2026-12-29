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


@pytest.mark.case_name("Dual LM51772 stop and explicit boot latch acknowledgement")
@pytest.mark.parametrize("case", [
    "dual_off", "stuck_second", "forced", "uv_clean", "uv_sticky", "uv_mixed",
    "uv_residual", "uv_no_pd", "uv_during", "uv_late", "uv_en2",
])
def test_dual_enable(start_native, case):
    verify_case(start_native, case)
