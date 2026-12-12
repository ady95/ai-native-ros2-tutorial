from hello_ros.hello_logic import count_skipped, parse_hello_number
import pytest


@pytest.mark.parametrize('text, expected', [
    ('hello 1', 1),
    ('hello 42', 42),
    ('hello 0', 0),
    ('hello 007', 7),
    ('  hello 5\n', 5),
])
def test_parse_valid(text, expected):
    assert parse_hello_number(text) == expected


@pytest.mark.parametrize('text', [
    '',
    'hello',
    'hello ',
    'hello x',
    'hello -3',
    'hello 1 2',
    'bye 3',
    'hello1',
])
def test_parse_invalid(text):
    assert parse_hello_number(text) is None


def test_first_message_never_skipped():
    assert count_skipped(None, 17) == 0


def test_consecutive_not_skipped():
    assert count_skipped(4, 5) == 0


def test_gap_counted():
    assert count_skipped(4, 8) == 3


def test_duplicate_or_older_not_skipped():
    assert count_skipped(5, 5) == 0
    assert count_skipped(5, 2) == 0
