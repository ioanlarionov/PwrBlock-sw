import pytest
from modules.native import build

@pytest.fixture(scope="session")
def native(tmp_path_factory):
    return build(tmp_path_factory.mktemp("protections"))

@pytest.fixture(scope="session")
def driver_native(tmp_path_factory):
    from modules.native import build_drivers
    return build_drivers(tmp_path_factory.mktemp("drivers"))
