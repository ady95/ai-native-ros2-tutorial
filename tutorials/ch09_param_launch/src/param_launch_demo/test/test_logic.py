from param_launch_demo.logic import check_message, format_beat, is_stale


def test_format_beat():
    assert format_beat('tb3', 'alive', 3) == 'tb3: alive #3'


def test_is_stale():
    assert is_stale(None, 10.0, 1.5)
    assert not is_stale(9.0, 10.0, 1.5)
    assert is_stale(8.0, 10.0, 1.5)


def test_check_message():
    assert check_message('alive') == (True, '')
    assert not check_message('')[0]
    assert not check_message('   ')[0]
    assert not check_message('x' * 65)[0]
