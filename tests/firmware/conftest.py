import pytest
from modules.native import build_native


@pytest.fixture(scope="session")
def native(tmp_path_factory):
    return build_native(tmp_path_factory.mktemp("firmware-native"))
