import pytest
from modules.native import check


@pytest.mark.case_name("Button: clear consumes first press; second press enables output")
@pytest.mark.requirements("REQ-CTRL-003", "REQ-CTRL-005")
@pytest.mark.parametrize("reason", [1, 2, 4, 8, 15], ids=["OVP", "OCP", "OPP", "OTP", "combined"])
def test_button_clear_then_separate_on(native, reason):
    check(native, "button_cleared", reason)


@pytest.mark.case_name("Button: active fault cannot be cleared or bypassed")
@pytest.mark.requirements("REQ-PROT-003", "REQ-PROT-005", "REQ-CTRL-003")
@pytest.mark.parametrize("reason", [1, 2, 4, 8, 15], ids=["OVP", "OCP", "OPP", "OTP", "combined"])
def test_button_active_fault_stays_off(native, reason):
    check(native, "button_active", reason)


@pytest.mark.case_name("Button: OTP at and above 80 C rejects reset")
@pytest.mark.requirements("REQ-OTP-002")
@pytest.mark.parametrize("temperature_code", [10240, 10368], ids=["80C", "81C"])
def test_button_hot_otp_stays_off(native, temperature_code):
    check(native, "button_hot", temperature_code)


@pytest.mark.case_name("Button: monitor failure remains inhibited")
def test_button_monitor_failure_stays_off(native):
    check(native, "button_monitor")


@pytest.mark.case_name("Button: ordinary ON and OFF without a fault")
@pytest.mark.requirements("REQ-CTRL-002")
def test_button_normal_toggle(native):
    check(native, "button_normal")


@pytest.mark.case_name("Button: trip during press handling cannot produce a stale ON")
@pytest.mark.parametrize("concurrent_clear", [0, 1], ids=["trip", "trip-and-SCPI-clear"])
def test_button_fault_during_action(native, concurrent_clear):
    check(native, "button_race", concurrent_clear)


@pytest.mark.case_name("Button: queued ON is invalid after a trip and clear")
def test_button_queued_on_invalidated(native):
    check(native, "button_queued_race")
