import pytest
from modules.native import verify_case


@pytest.mark.case_name("OFF independent of I2C and monitor faults")
@pytest.mark.parametrize("case", ["off", "fault_off", "uninitialized_on", "reset", "poll_error", "stale_on"])
def test_output_disable(native, case):
    verify_case(native, case)


@pytest.mark.case_name("Stopped DIV10/DIV20 selection at 4 V and 1–32 V limits")
@pytest.mark.parametrize("case", ["threshold", "range_off", "range_on", "calibration", "limits", "same_range", "32_to_20", "low_start", "switch_on", "switch_off", "conv_en_only"])
def test_voltage_range(native, case):
    verify_case(native, case)


@pytest.mark.case_name("I2C and unexpected divider faults leave output disabled")
@pytest.mark.parametrize("case", ["fail_reads", "fail_writes", "bad_readback", "unexpected_divider", "switch_i2c", "switch_fault", "cancel", "divider_trace"])
def test_range_faults(native, case):
    verify_case(native, case)


@pytest.mark.case_name("Input reverse-energy protection configured before power-stage enable")
@pytest.mark.parametrize("case", ["ivp", "ivp_write_failure", "ivp_bad_readback", "ivp_d3_write_failure", "ivp_d3_bad_readback"])
def test_input_voltage_protection(native, case):
    verify_case(native, case)


@pytest.mark.case_name("DIV10 EEPROM migration, independent writes, readback and CRC fallback")
def test_divider_storage(tmp_path):
    import subprocess
    from modules.native import build_native
    subprocess.run([build_native(tmp_path, "test_storage_native.c")], check=True)
