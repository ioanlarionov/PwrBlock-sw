# Attended CC capture via SCPI

Use one image for all fixtures. Build in a fresh directory with
`-DQ10_COMMISSIONING=ON -DBENCH_SCPI=ON -DUSB_MODE=cdc`.
This mode uses the calibrated 20 mΩ path on 1126002 throughout the pulse.
It does not select 220 mΩ at low current. The legacy fixture-specific
builds have different behavior. The old 6 Ω build option is retired.

## Controls

| SCPI command | Units | Behavior |
| --- | --- | --- |
| `VOLT`, `VOLT?` | V | DIV20 setpoint from 3.3 to 32 in 0.02 V increments |
| `CURR`, `CURR?` | A | Setpoint from 0.050 to 3.200 in 0.001 A increments |
| `VOLT:PROT:LEV`, `CURR:PROT:LEV` | V, A | Independent protection thresholds in 0.01 increments |
| `DIAG:RES:WAIT`, `DIAG:RES:HOLD` | s | 0.001–2 and 0.001–1 respectively, in 0.001 s increments |
| `OUTP ON`, `OUTP OFF` | | Request a finite capture or cancel it |
| `OUTP:PROT:EFF?`, `OUTP:PROT:TRIP?` | | Effective INA229 levels and latched faults |

Read the supported ranges using `VOLT? MAX`, `CURR? MIN`,
`VOLT:PROT:LEV? MAX` and `CURR:PROT:LEV? MAX`. These are interface limits.
Check the actual PD budget, load pulse rating and wiring for each test.
The output voltage and current must be below their respective protection
levels. Changing a comparator cancels pending and active starts.

### Example setup with output off

Use a verified instrument session. Check identity, OFF, discharge, PD status,
the protection latch and the fixture first. The following commands only set
the parameters. Skip writes to a protection level if it already matches.

```text
VOLT:PROT:LEV 20.2
CURR:PROT:LEV 3.3
VOLT 20
CURR 2.8
DIAG:RES:WAIT 2
DIAG:RES:HOLD 1
```

Read each value back with the corresponding query. Check `SYST:ERR:COUN?`
and `OUTP:PROT:TRIP?` before a separate attended start. Never assume a
rejected command has changed a setting. The helper `configure(write, query, ...)`
in [cc_scpi.py](../tools/cc_scpi.py) performs the settings and readbacks.
It never requests ON or clears faults.

## What ends a pulse

The converter must reach the 3.3 V startup stage in CV with the calibrated
start current capped at the lower of CURR and 0.7 A. A fixture drawing more
than this can prevent startup. The 15 ms marker and subsequent 5 ms delay
precede the target DAC and voltage writes. WAIT starts at target readback.
Two consecutive valid LM51772 CC indications start HOLD. The firmware checks
the actual CC bit throughout HOLD. A CC indication does not establish accuracy.

The independent cutoff covers WAIT + HOLD + 90 ms from converter enable.
Discharge before enable is separate. The driver stops on completion, CC loss
during HOLD, timeout, cancellation, hardware faults or failed interlocks.
Signed current and bus voltage checks use the selected OCP and OVP.
The controller does not compute a second threshold from nominal resistance,
current accuracy or expected voltage.

## Capture and evaluation on the host

After completion and OFF, save the whole `DIAG:RES?` reply, including the
phase (4 means complete), even on failure. `DIAG:RES:POIN?` gives the number
of frozen samples. Read each `DIAG:RES:DATA? <index>` from zero. Fields are
pair time in µs from rise, mV, mA, mode lag in µs, register 0x21 and status
0x78. `read_trace(query)` returns the summary and CSV-compatible sample rows
with separate measurement and mode times relative to the DAC write.
There is no need to read MCU memory or depend on symbol addresses.

`assess` evaluates actual V/I and current error for samples with CC set.
Choose the load, tolerance and start of the analysis window on the PC.
For example, the following command analyzes a saved file with no device I/O.

```text
python tools/cc_scpi.py capture.csv --load-ohm 6 --tolerance-pct 10 --current-a 2.8 --from-ms 60
```

Report completion, CC state and measurement deviations separately. INA229
is the onboard reference. A load estimate during capacitor charging includes
the charging current. It is not a measurement of the resistor alone.
