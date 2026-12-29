"""SCPI captures and legacy 10 ohm command tuples. No hardware connections."""
from pathlib import Path
from struct import pack, unpack

import pytest
from modules.native import build_native, verify_case


def f32(value):
    return unpack("<f", pack("<f", value))[0]


@pytest.mark.case_name("Fixed shunt SCPI transfer, bounds, stale trim and load stop")
@pytest.mark.parametrize("ohms,ma", [(10, i) for i in range(1000, 3001, 100)] +
                                    [(6, i) for i in range(2800, 3001, 100)])
def test_high_range(tmp_path, ohms, ma):
    refit = int(f32(f32(ma * f32(.988754094)) + f32(-8.32462120)))
    code = round(refit * .020 * 10 * (218 / 68) / 1000 * 4095 / 2.5)
    source = tmp_path / "test_high_range.c"
    driver = Path(__file__).with_name("test_resistor_native.c").resolve().as_posix()
    generic = "#define BENCH_SCPI" if ohms == 6 else ""
    source.write_text(f"""{generic}
#define BENCH_10R_SCPI
#define BENCH_30R_SCPI
#define SCPI_TEST_MA {ma}
#define SCPI_TEST_OCP {ma + 300}
#define SCPI_REFIT_CODE {code}U
#include "{driver}"
""")
    exe = build_native(tmp_path, str(source))
    for mode in ("refit", "refit_boot", "old_profile", "stale", "unlocked", "measured",
                 "slow_cc", "frame264", "bad_dac", "wrong_pair", "partial_pair",
                 "charge_limit", "charge_ocp", "charge_ovp", "charge_never", "stop_hold",
                 "start_r_low", "start_r_high", "r_low", "r_high", "still_moving",
                 "late_mv", "wrong_r", "final_r", "pos", "neg", "tick_cutoff",
                 "contract", "loss", "cancel", "sovl", "suvl", "charged", "en2", "uv"):
        verify_case(exe, mode)
    if ohms == 6:
        for mode in ("start_dac", "early_cc", "dac", "lost_cc", "wrong_load", "charging",
                     "near_ovp", "reverse_trip", "hold_low"):
            verify_case(exe, mode)
        for mode in ("ovp_queued", "ocp_queued", "ovp_live", "ocp_live", "bad_ovp"):
            verify_case(exe, mode)
    if ma == 1600:
        verify_case(exe, "frame301")


@pytest.mark.case_name("Independent 002 setpoints and protection levels")
@pytest.mark.parametrize("mv,ma,ocp,ovp", [
    (17300, 2800, 3100, 19000),
    (18700, 2800, 3100, 19000),
    (18700, 2801, 3120, 18980),
    (18400, 2900, 3170, 19000),
    (18800, 3000, 3300, 19000),
    (20000, 3000, 3300, 20200),
    (12540, 1853, 2240, 14000),
    (12540, 1851, 2240, 14000),
])
def test_independent_scpi(tmp_path, mv, ma, ocp, ovp):
    refit = int(f32(f32(ma * f32(.988754094)) + f32(-8.32462120)))
    code = round(refit * .020 * 10 * (218 / 68) / 1000 * 4095 / 2.5)
    source = tmp_path / "independent.c"
    driver = Path(__file__).with_name("test_resistor_native.c").resolve().as_posix()
    source.write_text(f"""#define BENCH_SCPI
#define BENCH_10R_SCPI
#define BENCH_30R_SCPI
#define SCPI_TEST_MA {ma}
#define SCPI_TEST_OCP {ocp}
#define SCPI_REFIT_CODE {code}U
#define COMMAND_MV {mv}
#define TEST_OVP {ovp}
#include "{driver}"
""")
    exe = build_native(tmp_path, str(source))
    for mode in ("refit", "refit_boot", "stale", "unlocked", "charge_ocp", "charge_ovp",
                 "late_mv", "stop_hold", "tick_cutoff", "ovp_live", "ocp_live", "no_cc"):
        verify_case(exe, mode)


@pytest.mark.case_name("Long CC wait and timed hold with trace on 6 ohms")
@pytest.mark.parametrize("mv,ma,ocp,ovp,code", [
    (18700, 2800, 3100, 19000, 2899),
    (20000, 2800, 3300, 20200, 2899),
    (20000, 3000, 3300, 20200, 3106),
])
def test_long_cc(tmp_path, mv, ma, ocp, ovp, code):
    source = tmp_path / "long_cc.c"
    driver = Path(__file__).with_name("test_resistor_native.c").resolve().as_posix()
    source.write_text(f"""#define BENCH_SCPI
#define BENCH_10R_SCPI
#define BENCH_30R_SCPI
#define LONG_CC
#define SCPI_TEST_MA {ma}
#define SCPI_TEST_OCP {ocp}
#define SCPI_REFIT_CODE {code}U
#define COMMAND_MV {mv}
#define TEST_OVP {ovp}
#include "{driver}"
""")
    exe = build_native(tmp_path, str(source))
    for mode in ("refit", "slow_cc", "no_cc", "lost_cc", "tick_cutoff", "stop_hold",
                 "charge_ovp", "charge_ocp", "cancel", "ocp_live", "ovp_live"):
        verify_case(exe, mode)
    if (mv, ma) == (20000, 2800):
        verify_case(exe, "frame372")


@pytest.mark.case_name("Load-independent CC on the fixed shunt")
@pytest.mark.parametrize("ohms,mv,ma,ocp,ovp", [
    (80, 5000, 50, 300, 5500),
    (10, 5000, 400, 450, 5100),
    (8, 20000, 2000, 2500, 20100),
    (10, 32000, 3100, 3500, 33000),
    (6, 20100, 3200, 5000, 20200),
])
def test_scpi_load(tmp_path, ohms, mv, ma, ocp, ovp):
    trim = max(50, int(f32(f32(ma * f32(.988754094)) + f32(-8.32462120))))
    code = round(trim * .020 * 10 * (218 / 68) / 1000 * 4095 / 2.5)
    source = tmp_path / "scpi_load.c"
    driver = Path(__file__).with_name("test_resistor_native.c").resolve().as_posix()
    source.write_text(f"""#define BENCH_SCPI
#define BENCH_10R_SCPI
#define BENCH_30R_SCPI
#define SCPI_TEST_MA {ma}
#define SCPI_TEST_OCP {ocp}
#define SCPI_REFIT_CODE {code}U
#define COMMAND_MV {mv}
#define TEST_OVP {ovp}
#define TEST_R {ohms}
#include "{driver}"
""")
    exe = build_native(tmp_path, str(source))
    for mode in ("refit", "near_ovp", "stop_hold", "charge_limit", "lost_cc"):
        verify_case(exe, mode)
