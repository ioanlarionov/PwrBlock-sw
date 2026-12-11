import pytest
from modules.native import check

@pytest.mark.case_name("Protection defaults and hardware register configuration")
@pytest.mark.requirements("REQ-OCP-003","REQ-OVP-003","REQ-OPP-004","REQ-OTP-001")
def test_defaults(native):
    check(native,"defaults")

@pytest.mark.case_name("Hardware fault remains latched; clear never enables output")
@pytest.mark.requirements("REQ-PROT-004","REQ-PROT-005","REQ-PROT-006")
@pytest.mark.parametrize("reason",[1,2,4,8,15],ids=["OVP","OCP","OPP","OTP","combined"])
def test_latch_and_reason(native,reason):
    check(native,"trip",reason)

@pytest.mark.case_name("OTP: hot startup, equality, cooling and explicit reset")
@pytest.mark.requirements("REQ-OTP-001","REQ-OTP-002","REQ-OTP-003")
@pytest.mark.parametrize("scenario",["hot_boot","hot_clear","cool_no_clear","negative_temperature"])
def test_temperature(native,scenario):
    check(native,scenario)

@pytest.mark.case_name("Thresholds: range, resolution, quantization and independence")
@pytest.mark.requirements("REQ-OCP-001","REQ-OCP-002","REQ-OVP-001","REQ-OVP-002","REQ-OPP-002")
@pytest.mark.parametrize("kind",[0,1,2],ids=["OVP","OCP","OPP"])
def test_thresholds(native,kind):
    check(native,"limits",kind)

@pytest.mark.case_name("Read/write failures keep output inhibited")
@pytest.mark.parametrize("position",range(1,26))
def test_initialization_io_failure(native,position):
    check(native,"init_failure",position)

@pytest.mark.case_name("Monitor reset, communication loss and interrupted clear")
@pytest.mark.parametrize("scenario",["read_failure","write_failure","bad_readback","monitor_reset",
                                    "threshold_drift","edit_latched","clear_race","set_poll_failure"])
def test_fail_closed(native,scenario):
    check(native,scenario)

@pytest.mark.case_name("Real SCPI parser: limits, reason and prohibited protection disable")
@pytest.mark.parametrize("scenario",["scpi_valid","scpi_invalid","scpi_faults"])
def test_scpi(native,scenario):
    check(native,scenario)

@pytest.mark.case_name("Real GPIO driver: inhibit, ALERT and stale queued ON")
def test_gpio_interlock(driver_native):
    check(driver_native,"gpio")

@pytest.mark.case_name("INA229 writes do not corrupt the previous read destination")
def test_spi_write_destination(driver_native):
    check(driver_native,"spi_write_destination")

@pytest.mark.case_name("Diagnostic OPP 110 W: SCPI boundary and exact register scaling")
def test_opp_110w_boundary(native):
    check(native, "scpi_opp_110")

@pytest.mark.case_name("A new averaged fault during clear keeps the output inhibited")
@pytest.mark.parametrize("reason",[1,2,4,8],ids=["OVP","OCP","OPP","OTP"])
def test_averaged_clear(native,reason):
    check(native,"clear_averaged_fault",reason)

@pytest.mark.case_name("Lost SLOWALERT configuration blocks fault reset")
def test_lost_slowalert(native):
    check(native,"lost_slowalert")
