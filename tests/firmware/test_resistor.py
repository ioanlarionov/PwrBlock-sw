"""Run the bounded resistor firmware against host fakes only."""
import pytest
from modules.native import build_native, verify_case
from pathlib import Path


@pytest.fixture(scope="session", params=[80, 25, 30, "80_50ma", 150, 200, 250, 279, 280, "scpi280", "scpi281", "scpi281_450", "scpi281_500", "scpi281_550"] + [f"scpi{i}_1250" for i in range(400, 901, 100)])
def resistor_native(tmp_path_factory, request):
    if str(request.param).startswith("scpi"):
        folder = tmp_path_factory.mktemp(f"{request.param}-native")
        source = folder / "test_scpi_transfer.c"
        driver = Path(__file__).with_name("test_resistor_native.c").resolve().as_posix()
        ma, _, limit = request.param[4:].partition("_")
        ten_ohm = "#define BENCH_10R_SCPI\n" if limit == "1250" else ""
        source.write_text(ten_ohm + f'#define BENCH_30R_SCPI\n#define SCPI_TEST_MA {ma}\n'
                          f'#define SCPI_TEST_OCP {limit or 400}\n#include "{driver}"\n')
        return build_native(folder, str(source))
    if request.param in (150, 200, 250, 279, 280):
        folder = tmp_path_factory.mktemp(f"transfer{request.param}-native")
        source = folder / "test_transfer.c"
        driver = Path(__file__).with_name("test_resistor_native.c").resolve().as_posix()
        source.write_text(f'#define BENCH_30R_CC_MA {request.param}\n#include "{driver}"\n')
        return build_native(folder, str(source))
    source = f"test_resistor_{request.param}_native.c" if request.param != 80 else "test_resistor_native.c"
    return build_native(tmp_path_factory.mktemp(f"resistor{request.param}-native"), source)


@pytest.mark.case_name("resistor single run, timing and signed OCP checks")
@pytest.mark.parametrize("case", [
    "flat", "missed", "rise_spi", "late_edge", "bad_adc", "old_cc9", "bad_ovp", "ovp",
    "frame89", "charge_limit", "charge_ocp", "charge_ovp", "charge_never", "rearm_charge",
    "overshoot", "bad_dac", "late_i2c", "slow_cc", "cancel_dvs",
    "frame81", "charging", "partial_pair", "wrong_pair", "cancel_pair",
    "settling", "still_moving", "settle_fault", "final_r",
    "cc_zero", "measured", "no_cc", "lost_cc", "early_cc", "uv_cc", "oc_cc",
    "wrong_r", "bus_cc", "dac", "nominal", "boot", "wrap", "cal", "old", "uv", "en2", "bus", "current",
    "ocp", "charged", "spi", "sovl", "suvl", "uv_run", "open", "high", "wrong_load", "frame97", "frame101_load",
    "wrong_mv", "pd", "deadline", "clock", "cancel", "alert", "loss",
    "contract", "monitor", "stuck", "button", "race", "pos", "neg", "late_ma", "late_mv",
])
def test_resistor(resistor_native, case):
    verify_case(resistor_native, case)
    if case == "deadline" and "_1250-native" in str(resistor_native):
        verify_case(resistor_native, "tick_cutoff")
        verify_case(resistor_native, "frame264")
        for trim in ("wrong_trim", "refit", "refit_boot", "stale", "unlocked"):
            verify_case(resistor_native, trim)
        for boundary in ("edge_low", "edge_high", "hold_low", "hold_high", "mv_low", "mv_high"):
            verify_case(resistor_native, boundary)
        if "scpi400_1250-native" in str(resistor_native):
            verify_case(resistor_native, "frame208")
