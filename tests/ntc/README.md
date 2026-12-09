# CMFX 103F3435 conversion regression

Source: manufacturer approval sheet dated 2020-11-12, R/T table pp. 10-13:
https://datasheet.lcsc.com/datasheet/pdf/deccc9d73d43a4fc6b2c278d66e232f6.pdf?productCode=C2889040

The CSV records nominal resistance and component temperature tolerance (not the
complete board measurement uncertainty). Visually checked anchors include
25 C / 10000 ohm, 50 C / 4101 ohm, 70 C / 2180 ohm, 85 C / 1414 ohm.
Firmware uses the nominal 1-degree table with piecewise-linear interpolation
in resistance. It does not fit a single constant B or apply per-board offsets.
The operating range is -40..125 C. Outside it, readings saturate at the endpoint;
this is not open/short/ADC failure detection. The existing voltage clamp remains.
NTC SCPI serialization uses signed millidegrees, including below-zero readings.

Run pytest from this directory. NTC_TEST_LIBRARY must point to a host shared
library built from ../../src/ntc/ntc.c and adc_stub.c with ../../src on the include
path. No hardware dependencies or instrument access. Tests exercise production
C conversion, voltage-divider integration, ADC quantization, monotonicity and
bounds. Matching the nominal table is not physical sensor calibration.
