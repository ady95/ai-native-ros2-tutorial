from trajectory_basics.waypoints import (DEFAULT_PLAN, error_name, ErrorTracker, HOME,
                                         peak_joint_speed, scale_plan)


def test_error_names():
    assert error_name(0) == 'SUCCESSFUL'
    assert error_name(-2) == 'INVALID_JOINTS'
    assert error_name(-4) == 'PATH_TOLERANCE_VIOLATED'
    assert error_name(-99) == 'UNKNOWN(-99)'


def test_scale_plan_keeps_positions():
    fast = scale_plan(DEFAULT_PLAN, 0.5)
    assert [q for q, _ in fast] == [q for q, _ in DEFAULT_PLAN]
    assert fast[-1][1] == DEFAULT_PLAN[-1][1] * 0.5


def test_peak_speed_doubles_when_twice_as_fast():
    slow = peak_joint_speed(DEFAULT_PLAN, HOME)
    fast = peak_joint_speed(scale_plan(DEFAULT_PLAN, 0.5), HOME)
    assert abs(fast - 2 * slow) < 1e-9


def test_error_tracker():
    t = ErrorTracker(2)
    assert t.worst() is None
    t.add([0.01, -0.03])
    t.add([-0.02, 0.01])
    assert t.max_abs == [0.02, 0.03] and t.worst() == 0.03
