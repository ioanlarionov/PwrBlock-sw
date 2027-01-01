"""Exercise the USB command path against the production regulator and simulated hardware."""
import pytest
from modules.native import build_native, verify_case


@pytest.mark.case_name("SCPI reset, output status and OFF priority")
def test_scpi_output(tmp_path):
    exe = build_native(tmp_path, "test_scpi_native.c")
    for case in ("status", "reset", "reset_full", "reset_io", "reset_timeout",
                 "reset_stale", "reset_init", "off_full", "off_stale", "off_fault"):
        verify_case(exe, case)
