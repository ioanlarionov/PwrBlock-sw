"""Ordinary ON, live operation and shutdown on the 20 mOhm path."""
import pytest
from modules.native import build_native, verify_case


@pytest.mark.case_name("Q10 continuous operation without a CC deadline")
def test_continuous(tmp_path):
    exe = build_native(tmp_path, "test_continuous_native.c")
    for mode in ("hold", "low", "divider", "button", "uv", "residual", "shunt",
                 "ramp_33", "ramp_4", "ramp_timeout", "ramp_status", "ramp_corrupt",
                 "ramp_ocp", "ramp_high", "ramp_cancel",
                 "max_old", "max_new", "max_edge", "max_invalid", "max_bad_target",
                 "readback", "cancel", "loss", "ocp", "dac", "button_stop", "trip", "error",
                 "live_ok", "live_droop", "live_timeout", "live_cancel", "live_loss",
                 "live_fault", "live_cc", "live_write", "live_restore", "live_readback"):
        verify_case(exe, mode)


@pytest.mark.case_name("Q10 restart after confirmed discharge time with both zero checks")
def test_restart_after_off(tmp_path):
    exe = build_native(tmp_path, "test_continuous_native.c")
    for mode in ("immediate", "partial", "round", "edge", "long", "wrap", "button",
                 "bad_stop", "reset", "generation", "poll", "d0", "en2", "read",
                 "loss", "cancel", "gate_cancel", "residual", "config", "div10"):
        verify_case(exe, "restart_" + mode)


@pytest.mark.case_name("Count verified discharge during OCP without rearming the output")
def test_background_discharge(tmp_path):
    exe = build_native(tmp_path, "test_continuous_native.c")
    for mode in ("boot", "immediate", "early", "late", "retry_off", "stale_on",
                 "d0", "en2", "force", "d2", "pins", "io", "status",
                 "loss", "residual", "failed_stop", "blocked", "cancel"):
        verify_case(exe, "background_" + mode)
