# Q10 cold start on 1126002

## Continuous operation

The default Q10 build with no resistor profile selected uses Q10_CONTINUOUS.
For the serial interface build in a fresh directory with
`-DQ10_COMMISSIONING=ON -DUSB_MODE=cdc`. The output remains active in CV
or CC until OFF, a button press, loss of power or a fault. There is no
capture deadline. `OUTP:MODE?` reports OFF, START, CV or CC using the
regulator poll of LM51772 CC_OPERATION. `OUTP?` reports the gate state.
Set voltage, current and protections with the usual SCPI commands. A
comparator change disconnects the output and requires a new ON.

Board 1126002 uses Q9 on the fixed 20 mΩ path. INA229 uses a separate
measurement shunt. Both polarities of OCP are armed, with 1052 µs shunt
and 50 µs VBUS conversions. At boot the limits are 9 V and 0.4 A, so
check the protection settings before enabling a load. Calibration is
read from storage. Fast capture builds remain optional for comparison
with historical data. See [SCPI capture mode](cc-scpi.md).

Check the actual fitted parts and voltage ratings, including FL2, before
increasing voltage. Disconnect external sources from the output.

On PD setup the firmware selects 5 V / 0.5 A instead of recalling a preset.
It leaves the terminal gate and conversion disabled. It keeps existing calibration data. No shunt switching.

## Order of operations

1. A button or OUTP ON request checks PD, the monitor, Q9 selection GPIO,
   voltage configuration and interlocks. Keep PB14 low. Stop conversion
   via D0.CONV_EN. D2 selects 25 mA discharge with conversion disabled.
2. While stopped, program and verify the lower of the target and 3.3 V.
   Allow 2.6 s for discharge, including eligible time already spent OFF
   (see below). Require STATUS_BYTE = 0x40 and two signed
   INA229 VBUS readings within ±50 mV of zero, 110 ms apart.
3. Request Q10 conduction with conversion still stopped. Recheck VBUS,
   configuration, OFF and interlocks after 110 ms. Only then enable conversion.
4. Time the first fast VBUS reading over 50 mV. With the lower of the
   calibrated current and the calibrated 700 mA ceiling, check the initial
   voltage, LM mode and protections starting at 13 ms. DIV20 retains the
   single sample. On DIV10, repeat after one RTOS tick while CV is low or
   STATUS_BYTE is still OFF. Require CV within ±200 mV with clear status
   or valid current limiting by 30 ms from the first VBUS crossing.
   Keep Q9 selected. Mark the transfer when ready, no earlier than 15 ms.
   Five milliseconds later write the calibrated operating DAC code, then
   issue both target bytes in one transaction. Verify readback and return
   to the normal regulator loop. Both CV and CC are valid operating states.
5. For these checks change the divider only with OUTP OFF. After a tracking
   failure, disconnect Q10 and stop conversion. If a temporary startup
   code was used, verify the stopped stage and restore the calibrated target
   with readback before the next range selection. Reject unknown codes.
   OFF, PD loss and trips invalidate outstanding requests. A second
   button press during startup cancels it. Failed starts need a new request.
   An unconfirmed power-stage stop also disables LM_EN and requires setup.

### Restart timing in continuous mode

On OFF the worker first drops the Q10 request and verifies both conversion
enables are clear. The worker also watches for a stopped stage during idle
polls, including after a cancelled start or an asynchronous protection trip.
It starts the clock on the first observation of stable PD, Q10 commanded off,
LM_EN high, the 20 mΩ path selected, both enables and FORCE_DISCH clear,
D2 in discharge mode and STATUS_BYTE = 0x40. Time before the worker confirms
the stop is excluded. Each idle poll rechecks those conditions.

The clock can run with a latched OCP. Clearing the fault still requires a
separate action. Clearing, setting a threshold and repeating OFF cancel
older ON requests without restarting a continuously verified discharge.
Button and SCPI starts still need a fresh request and all the usual interlocks.
They consume the timestamp once and recheck the stopped state before
rewriting any enables. With the 1 kHz tick the remaining delay is
`max(0, 2600 ms - elapsed OFF time)`, rounded up to 5 ms polling slices.
An immediate restart therefore waits the full interval. After at least
2.6 s OFF the first zero check can start immediately after configuration.
Both 110 ms checks and the ramp sequence still apply.

Cold setup, a failed start, an unexpected status or loss of the verified
conditions discard the previous timestamp. A later successful observation
can start a new interval. Without a verified interval the full wait
applies to the next eligible start. A failed interlock still blocks ON.
To validate on the bench, compare an immediate restart and a restart after
3 s OFF at the same setpoint. Observe TP51 before the TP54 gate request and
check the load-side voltage independently.

## Observability

DIAG:STAR? returns phase, latest signed terminal mV, programmed mV and last
LM status in decimal. INT32_MIN and 256 mark unavailable measurements and
status. Phase values are 0 idle, 1 discharging, 2 ramping, 3 running,
4 no PD, 5 interlock, 6 residual or invalid VBUS, 7 register/status failure,
8 tracking failure and 9 cancelled. Use OUTP?, SOUR:STAT? and the trip
query alongside this trace. The gate request alone does not prove regulation.

## Limits

INA229 VBUS senses VOUT on the load side of Q10. LM51772 registers 0x0C
and 0x0D expose a target. STATUS_BYTE.OFF is not a voltage measurement.
The discharge budget assumes up to 1.30 mF at 32 V and 17.5 mA. Neither
this estimate nor the GPIO readback detects every open connection, a
failed discharge path or actual conduction of a P-channel MOSFET near 0 V.
The ±50 mV test only checks the terminal side. There is no independent
measurement of TP51, no precharge bypass and no added ISNS clamp on rev.1.
Charging current still flows through the shunt. Validate the first start
with an oscilloscope before load testing. The nominal discharge budget and
tracking limits require bench confirmation. No automatic fault clearing
is performed by the cold-start sequence.

Reference: [LM51772 Rev. D, sections 7.3.9 and 8](https://www.ti.com/lit/ds/symlink/lm51772.pdf#page=38).
