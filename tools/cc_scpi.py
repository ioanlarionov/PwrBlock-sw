"""SCPI setup and post-run analysis for attended CC measurements.

Uses an existing instrument session. Never requests output, clears a latch,
or opens a port. Running this file from the command line reads a CSV only.
"""
import argparse
import csv
import json
from decimal import Decimal
from math import isfinite


def _idle(query):
    if int(query("OUTP?")) != 0:
        raise RuntimeError("Output is active")
    # Also rejects a queued or discharging run while the terminal is still OFF.
    count = int(query("DIAG:RES:POIN?"))
    if count < 0 or int(query("SYST:ERR:COUN?")):
        raise RuntimeError("Busy or SCPI error pending")
    return count


def configure(write, query, *, voltage_v, current_a, ovp_v, ocp_a, wait_s, hold_s):
    """Apply one point at OFF. The caller owns identity, PD and fixture checks."""
    settings = {
        "VOLT:PROT:LEV": ovp_v, "CURR:PROT:LEV": ocp_a,
        "VOLT": voltage_v, "CURR": current_a,
        "DIAG:RES:WAIT": wait_s, "DIAG:RES:HOLD": hold_s,
    }
    settings = {k: Decimal(str(v)) for k, v in settings.items()}
    if not all(x.is_finite() and x > 0 for x in settings.values()):
        raise ValueError("Expected finite positive settings")
    for key in ("VOLT", "CURR"):
        if settings[key] >= settings[key + ":PROT:LEV"]:
            raise ValueError(f"{key} must be below its protection level")
    _idle(query)
    if int(query("OUTP:PROT:TRIP?")):
        raise RuntimeError("Protection latched")
    for key, value in settings.items():
        if abs(Decimal(query(key + "?")) - value) > Decimal("0.00001"):
            write(f"{key} {value:f}")
            if int(query("SYST:ERR:COUN?")):
                raise RuntimeError(f"Command rejected: {key}")
    actual = {k: Decimal(query(k + "?")) for k in settings}
    _idle(query)
    if int(query("OUTP:PROT:TRIP?")) or any(
        abs(actual[k] - v) > Decimal("0.00001") for k, v in settings.items()
    ):
        raise RuntimeError("Protection trip or SCPI readback mismatch")
    return actual


def read_trace(query):
    """Read the frozen trace at OFF. Keep both timestamps on the DAC time axis."""
    count = _idle(query)
    trace = tuple(map(int, query("DIAG:RES?").split(",")))
    if len(trace) != 26 or count == 0:
        raise RuntimeError("Missing or incompatible trace")
    dac_us = trace[15] + trace[1]
    rows = []
    for index in range(count):
        pair, mv, ma, lag, mode, status = map(int, query(f"DIAG:RES:DATA? {index}").split(","))
        if rows and pair <= rows[-1]["t_pair_us_from_rise"]:
            raise RuntimeError("Non-monotonic trace")
        rows.append(dict(t_pair_ms_from_dac=(pair - dac_us) / 1000,
                         voltage_V=mv / 1000, current_A=ma / 1000,
                         t_mode_ms_from_dac=(pair + lag - dac_us) / 1000,
                         CC=int(bool(mode & 0x40)), reg21=mode, status78=status,
                         lag_us=lag, t_pair_us_from_rise=pair))
    if _idle(query) != count or trace != tuple(map(int, query("DIAG:RES?").split(","))):
        raise RuntimeError("Trace changed during readout")
    return trace, rows


def assess(rows, *, load_ohm, tolerance_pct, current_a, from_ms):
    """Report CC samples at/after from_ms relative to DAC. No instrument I/O."""
    if (not all(map(isfinite, (load_ohm, tolerance_pct, current_a, from_ms)))
            or min(load_ohm, current_a) <= 0 or tolerance_pct < 0):
        raise ValueError("Invalid reference or tolerance")
    selected = [r for r in rows if float(r["t_pair_ms_from_dac"]) >= from_ms]
    pairs = [(float(r["voltage_V"]), float(r["current_A"]))
             for r in selected if int(r["CC"]) == 1]
    if not pairs or any(not isfinite(v) or not isfinite(i) or i <= 0 for v, i in pairs):
        raise ValueError("Missing CC samples or invalid V/I")
    resistance = [v / i for v, i in pairs]
    errors = [100 * (i / current_a - 1) for _, i in pairs]
    return dict(cc_samples=len(pairs), non_cc_samples=len(selected) - len(pairs),
                load_ohm_min=min(resistance), load_ohm_max=max(resistance),
                load_outside_count=sum(abs(r / load_ohm - 1) * 100 > tolerance_pct + 1e-9
                                       for r in resistance),
                current_error_pct_min=min(errors), current_error_pct_max=max(errors))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Review a saved CC trace offline")
    parser.add_argument("csv")
    for name in ("load-ohm", "tolerance-pct", "current-a", "from-ms"):
        parser.add_argument("--" + name, type=float, required=True)
    args = vars(parser.parse_args())
    with open(args.pop("csv"), encoding="utf-8-sig", newline="") as stream:
        print(json.dumps(assess(csv.DictReader(stream), **args), indent=2))
