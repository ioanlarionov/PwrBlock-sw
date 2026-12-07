import pytest
from modules.native import verify_native

@pytest.mark.case_name("HW-44 D23 control and isolation")
def test_button_rgb_and_isolation(tmp_path):
    verify_native(tmp_path)
