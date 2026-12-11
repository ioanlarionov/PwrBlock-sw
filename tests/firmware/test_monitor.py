import pytest
from modules.native import verify_case


@pytest.mark.case_name("Signed current survives monitor acquisition and SCPI reporting")
@pytest.mark.parametrize("milliamps", [-3000, -125, -1, 0, 1, 125, 3000])
def test_current_sign(monitor_native, milliamps):
    verify_case(monitor_native, str(milliamps))

@pytest.mark.case_name("Protection recheck covers a fresh full averaged window")
def test_averaged_recheck_wait(monitor_native):
    verify_case(monitor_native, "averaged_wait")
