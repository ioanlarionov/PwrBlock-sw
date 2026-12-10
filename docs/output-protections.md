# Output protections

The production protection logic is in `src/monitor/protection.c`. The monitor task owns
INA229 transactions through one I/O mutex. SCPI adapters are in
`src/control/protection_control.c`. The GPIO interlock is in the LM51772 board driver.
This build retains fixed DIV20, IVP, CMFX NTC conversion and the fixed 20 mOhm regulator
shunt for the repaired board. The INA229 measuring shunt remains a separate 30 mOhm shunt.

## Limits and SCPI

| Function | Set/query | Range and default |
| --- | --- | --- |
| OVP | `VOLT:PROT:LEV <V>` / `VOLT:PROT:LEV?` | 1–33 V, 10 mV input steps, default 33 V |
| OCP | `CURR:PROT:LEV <A>` / `CURR:PROT:LEV?` | 0.01–5 A, 10 mA steps, default 5 A |
| OPP | `POW:PROT:LEV <W>` / `POW:PROT:LEV?` | 0.01–96 W, 10 mW input steps, default 96 W |
| OTP | `TEMP:PROT:LEV?` | Fixed 80 C, INA229 die; no setter |
| Fault mask | `OUTP:PROT:TRIP?` | OVP=1, OCP=2, OPP=4, OTP=8, MONITOR=16 |
| Fault description | `OUTP:PROT:REAS?` | `NONE` or pipe-separated causes, e.g. `OVP|OCP` |
| Explicit reset | `OUTP:PROT:CLE` | Leaves output OFF; a fresh `OUTP ON` is required |
| Hardware thresholds | `OUTP:PROT:EFF?` | V, A, W, C in that order |

`CURR:PROT:CLE` remains an alias for clearing the combined protection latch.
`CURR:PROT:STAT?` always returns 1; `CURR:PROT:STAT OFF` is rejected.
Limit queries accept `MIN`/`MAX`. Setters reject nonfinite, out-of-range and off-grid
values rather than silently truncating. Limits return to defaults after restart; they
are not stored with calibration or presets.

INA229 BOVL resolution is 3.125 mV; OVP inputs are rounded to the closest code.
With CURRENT_LSB=5/2^19 A, the power threshold resolution is 1/128 W (7.8125 mW).
The OPP query returns the actual rounded hardware threshold, so a 0.01 W request
returns 0.0078125 W. `OUTP:PROT:EFF?` exposes all actual comparator thresholds.
Voltage is measured at INA229's upstream sense point, not at the output terminals.
CC/CV settings, calibration coefficients and the PD budget do not change these limits.

## Trip and reset sequence

1. INA229 uses active-low, unaveraged, **latched** ALERT (`ALATCH=1`). Its comparator
   asserts the existing hardware output-inhibit path; this does not wait for USB/SCPI.
2. The falling-edge ISR forces PB14 LOW and latches the MCU output inhibit. It does not
   perform SPI, RTOS waits, or queue operations. Every trip increments an output generation.
3. The monitor forces PB14 LOW **before** reading `DIAG_ALRT`, because that read clears
   the INA229 latch. It ORs the reported causes into the retained software mask.
4. Polling, LED changes, changing a limit, removing the load, and cooling never clear
   the software latch. Neither an ON request nor an old queued ON can bypass it. The
   generation is checked again inside the interrupt-masked GPIO write.
5. Explicit clear keeps PB14 LOW, checks configuration/readback, waits a full conversion
   cycle and checks all comparator conditions. OTP clear is rejected at or above 80 C.
   Successful clear only removes the inhibit; it never raises PB14.
6. A short physical button press with a retained fault calls the same explicit-clear
   path and is consumed, whether clear succeeds or is rejected. A separate later
   press toggles output. The press captures the output generation before checking
   faults, so a concurrent trip/clear cannot convert an old press into a new ON.

At boot the GPIO inhibit is already active. Only verified threshold/configuration writes
and a fresh temperature/conversion check can arm the output. Hot restart stays inhibited.
A threshold edit deliberately switches the output OFF, preserves existing fault causes,
and requires a new ON after the edit. Hardware comparators are never disabled during edits
or reset. To clear OVP, lower CV first: opening the output key does not necessarily remove
voltage from INA229's upstream measurement point.

`MONITOR` means communication, configuration, or monitor-integrity failure. It forces OFF
and requires a restart after fixing the cause; ordinary protection clear cannot hide it.
The NTC remains telemetry and a separate test-bench stop source; OTP here uses INA229 die.
LM51772 internal protections are separate and have not been retuned by this change.

## Verification

`tests/protections` is its own pytest root. Set `CC` to a host C compiler, then run
`python -m pytest` or `python -m pytest --hardpy-pt` there. It compiles actual production
C with a register model and the real SCPI parser. The GPIO and SPI buffer regression
cases compile the actual drivers. JSON HardPy output is local-only.

Cases cover all four faults and combinations, startup defaults, all limit increments,
latched OFF, hot boot and reset, cooling without restart, signed temperature, injected
I/O/readback failures, monitor reset, SCPI rejection and stale queued ON. The separate
`tests/firmware` root covers regulator/IVP/fixed-range regressions.

These are software results. They do not prove physical comparator accuracy, response time,
output discharge time, thermal placement, or protection against destructive faults.
The HIL suite uses reduced thresholds and low-energy stimuli before any full-power test.
