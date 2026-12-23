# Q10 cold start on 1126002

This branch builds an attended, no-load commissioning profile by default.
The board needs R120 = 20 mΩ, Q9 selected, R125 bypassed, and a working
LM51772 discharge path. First bench point is 5 V / 0.5 A with the load off.
Do not connect an external source to the output. Check the actual fitted
parts and voltage ratings, including FL2, before considering higher voltages.

On PD setup the firmware selects 5 V / 0.5 A instead of recalling a preset.
It leaves the terminal gate and conversion disabled. It keeps existing
calibration, protection thresholds and INA timing. No shunt switching.

## Order of operations

1. A button or OUTP ON request checks PD, the monitor, Q9 selection GPIO,
   voltage configuration and interlocks. Keep PB14 low. Stop conversion
   via D0.CONV_EN. D2 selects 25 mA discharge with conversion disabled.
2. While stopped, program and verify the lower of the target and 3.3 V.
   Wait 2.6 s for discharge. Require STATUS_BYTE = 0x40 and two signed
   INA229 VBUS readings within ±50 mV of zero, 110 ms apart.
3. Request Q10 conduction with conversion still stopped. Recheck VBUS,
   configuration, OFF and interlocks after 110 ms. Only then enable conversion.
4. Wait for a complete averaged measurement. Require VBUS within ±200 mV
   of the initial programmed voltage. Increase the target by at most 100 mV
   every 5 ms, verifying both bytes. Check VBUS at least every volt and
   at the final target, with STATUS_BYTE = 0. This tolerance is a startup
   interlock, not the output accuracy specification.
5. A live divider change disconnects Q10, stops conversion, switches the
   divider while stopped and uses the same cold-start checks before restoring
   ON. OFF, PD loss and trips invalidate outstanding requests. A second
   button press during startup cancels it. Failed starts need a new request.
   An unconfirmed power-stage stop also disables LM_EN and requires setup.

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
