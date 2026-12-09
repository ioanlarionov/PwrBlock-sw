import ctypes
import os
import pytest

@pytest.fixture(scope="session")
def converter():
    dll = ctypes.CDLL(os.environ["NTC_TEST_LIBRARY"])
    dll.ntc_temp_from_resistance.argtypes = [ctypes.c_float]
    dll.ntc_temp_from_resistance.restype = ctypes.c_int32
    dll.ntc_temp_get.restype = ctypes.c_int32
    dll.set_adc_voltage.argtypes = [ctypes.c_float]
    return dll
