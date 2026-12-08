import pytest
from modules.native import verify_case


@pytest.mark.case_name("R125 jumper: fixed 20 mOhm scaling without GPIO or I2C range changes")
@pytest.mark.parametrize("case", ["current_off", "current_on", "current_calibration"])
def test_fixed_current_range(native, case):
    verify_case(native, case)


@pytest.mark.case_name("Fixed shunt selected before converter startup")
def test_fixed_shunt_startup(native):
    verify_case(native, "fixed_shunt_startup")
