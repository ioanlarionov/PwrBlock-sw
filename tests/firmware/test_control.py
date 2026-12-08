import pytest
from modules.native import verify_case


@pytest.mark.case_name("OFF independent of I2C and monitor faults")
@pytest.mark.parametrize("case", ["off", "fault_off", "uninitialized_on", "reset", "poll_error"])
def test_output_disable(native, case):
    verify_case(native, case)


@pytest.mark.case_name("Recovery DIV20, 3.3–32 V limits and uninterrupted converter enable")
@pytest.mark.parametrize("case", ["threshold", "range_off", "range_on", "calibration", "limits", "same_range", "32_to_20"])
def test_voltage_range(native, case):
    verify_case(native, case)


@pytest.mark.case_name("I2C and unexpected divider faults leave output disabled")
@pytest.mark.parametrize("case", ["fail_reads", "fail_writes", "bad_readback", "unexpected_divider"])
def test_range_faults(native, case):
    verify_case(native, case)
