import pytest

from params import load


@pytest.fixture(scope="session")
def p():
    return load()
