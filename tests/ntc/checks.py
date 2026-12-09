import csv
import math
from pathlib import Path

with Path(__file__).with_name("cmfx103f3435.csv").open() as stream:
    POINTS = [(int(r["temperature_c"]), float(r["resistance_ohm"])) for r in csv.DictReader(stream)]

def check_nominal(dll, temperature, resistance):
    assert abs(dll.ntc_temp_from_resistance(resistance) - temperature * 1000) <= 1

def check_divider(dll, temperature, resistance):
    dll.set_adc_voltage(2.5 * 10000 / (10000 + resistance))
    assert abs(dll.ntc_temp_get() - temperature * 1000) <= 2

def check_adc(dll, temperature, resistance):
    code = round(4095 * 10000 / (10000 + resistance))
    dll.set_adc_voltage(code * 2.5 / 4095)
    assert abs(dll.ntc_temp_get() / 1000 - temperature) <= .12

def check_between_points(dll):
    maximum = 0
    for (t1, r1), (t2, r2) in zip(POINTS, POINTS[1:]):
        previous = dll.ntc_temp_from_resistance(r1)
        for i in range(1, 21):
            fraction = i / 20
            # Independent local log(R) vs 1/T interpolation reference.
            r = math.exp(math.log(r1) * (1-fraction) + math.log(r2) * fraction)
            expected = 1 / ((1-fraction)/(t1+273.15) + fraction/(t2+273.15)) - 273.15
            actual = dll.ntc_temp_from_resistance(r)
            assert actual >= previous
            assert t1*1000 <= actual <= t2*1000 + 1
            maximum = max(maximum, abs(actual/1000 - expected))
            previous = actual
    assert maximum < .02

def check_adc_range(dll):
    previous = -40000
    for code in range(4096):
        dll.set_adc_voltage(code * 2.5 / 4095)
        value = dll.ntc_temp_get()
        assert -40000 <= value <= 125000
        assert value >= previous
        previous = value
