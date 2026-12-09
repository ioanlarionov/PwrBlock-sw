import pytest
from checks import POINTS, check_nominal, check_divider, check_adc, check_between_points, check_adc_range

@pytest.mark.parametrize("temperature,resistance", POINTS)
def test_manufacturer_nominal_points(converter, temperature, resistance):
    check_nominal(converter, temperature, resistance)

@pytest.mark.parametrize("temperature,resistance", POINTS)
def test_divider_voltage_to_temperature(converter, temperature, resistance):
    check_divider(converter, temperature, resistance)

@pytest.mark.parametrize("temperature,resistance", POINTS)
def test_12_bit_adc_quantization(converter, temperature, resistance):
    check_adc(converter, temperature, resistance)

def test_intermediate_values_and_monotonicity(converter):
    check_between_points(converter)

def test_complete_adc_range_is_bounded_and_monotonic(converter):
    check_adc_range(converter)

@pytest.mark.parametrize("resistance,expected", [(0,125000),(-1,125000),(float("nan"),125000),(float("inf"),-40000),(1e9,-40000)])
def test_resistance_outside_table_saturates(converter, resistance, expected):
    assert converter.ntc_temp_from_resistance(resistance) == expected
