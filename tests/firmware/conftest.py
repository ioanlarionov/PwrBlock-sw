import pytest
from modules.native import build_native


@pytest.fixture(scope="session")
def native(tmp_path_factory):
    return build_native(tmp_path_factory.mktemp("firmware-native"))


@pytest.fixture(scope="session")
def monitor_native(tmp_path_factory):
    return build_native(tmp_path_factory.mktemp("monitor-native"), "test_monitor_native.c")


@pytest.fixture(scope="session")
def start_native(tmp_path_factory):
    return build_native(tmp_path_factory.mktemp("start-native"), "test_start_native.c")
