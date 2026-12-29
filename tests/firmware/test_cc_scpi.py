"""Software-only checks for the SCPI test client."""
import runpy
from pathlib import Path

import pytest

api = runpy.run_path(str(Path(__file__).resolve().parents[2] / "tools" / "cc_scpi.py"))
point = dict(voltage_v=20, current_a=2.8, ovp_v=20.2, ocp_a=3.3, wait_s=2, hold_s=1)


def session():
    state = {"OUTP": "0", "OUTP:PROT:TRIP": "0", "SYST:ERR:COUN": "0",
             "DIAG:RES:POIN": "0", "VOLT:PROT:LEV": "20.2", "CURR:PROT:LEV": "3.3",
             "VOLT": "5", "CURR": ".5", "DIAG:RES:WAIT": ".4", "DIAG:RES:HOLD": ".44"}
    writes = []

    def write(cmd):
        key, value = cmd.split()
        writes.append(cmd)
        state[key] = value

    def query(cmd):
        return state[cmd.removesuffix("?")]

    return state, writes, write, query


def test_configure():
    state, writes, write, query = session()
    api["configure"](write, query, **point)
    assert writes == ["VOLT 20", "CURR 2.8", "DIAG:RES:WAIT 2", "DIAG:RES:HOLD 1"]
    api["configure"](write, query, **point)
    assert len(writes) == 4
    state["CURR"] = "0.5"
    with pytest.raises(RuntimeError, match="mismatch"):
        api["configure"](lambda cmd: None, query, **point)


@pytest.mark.parametrize("key", ["SYST:ERR:COUN", "OUTP:PROT:TRIP", "OUTP"])
def test_blocked(key):
    state, writes, write, query = session()
    state[key] = "1"
    with pytest.raises(RuntimeError):
        api["configure"](write, query, **point)
    assert not writes


def test_trace():
    state, writes, _, query = session()
    state["DIAG:RES:POIN"] = "2"
    trace = [0] * 26
    trace[0], trace[1], trace[15] = 15, 5001, 15017
    state["DIAG:RES"] = ",".join(map(str, trace))
    state["DIAG:RES:DATA? 0"] = "1000,1234,100,800,0,0"
    state["DIAG:RES:DATA? 1"] = "996237,18492,2815,837,64,0"
    summary, rows = api["read_trace"](query)
    assert summary[0] == 15 and not writes
    assert rows[-1]["t_pair_ms_from_dac"] == 976.219
    assert rows[-1]["t_mode_ms_from_dac"] == 977.056
    for tolerance, outside in [(10, 0), (9, 1)]:
        result = api["assess"](rows, load_ohm=6, tolerance_pct=tolerance, current_a=2.8, from_ms=0)
        assert result["load_outside_count"] == outside
        assert result["load_ohm_max"] == pytest.approx(18.492 / 2.815)
    with pytest.raises(ValueError):
        api["assess"](rows[:1], load_ohm=6, tolerance_pct=10, current_a=2.8, from_ms=-100)
