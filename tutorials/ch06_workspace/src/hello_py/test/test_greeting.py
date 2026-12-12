from hello_py.greeting import make_greeting
import pytest


def test_basic():
    assert make_greeting('TurtleBot3', 1) == 'Hello, TurtleBot3! (1)'


def test_strips_spaces():
    assert make_greeting('  UR5e ', 2) == 'Hello, UR5e! (2)'


@pytest.mark.parametrize('name, count', [('', 1), ('   ', 1), ('ok', 0)])
def test_invalid(name, count):
    with pytest.raises(ValueError):
        make_greeting(name, count)
