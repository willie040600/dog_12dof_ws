from robot_dog_navigation.joint_state_check import joint_state_problem

NAMES = ['a', 'b', 'c']


def test_a_consistent_message_has_no_problem():
    assert joint_state_problem(NAMES, [1.0, 2.0, 3.0], [0.1, 0.2, 0.3], [4.0, 5.0, 6.0]) is None


def test_efforts_may_be_missing_entirely():
    """A robot without torque sensing sends no efforts: that is the leg odometry's own warning, not a malformed message."""
    assert joint_state_problem(NAMES, [1.0, 2.0, 3.0], [0.1, 0.2, 0.3], []) is None


def test_velocities_must_match_the_names():
    problem = joint_state_problem(NAMES, [1.0, 2.0, 3.0], [0.1, 0.2], [])
    assert problem is not None and 'velocity' in problem and '2' in problem and '3' in problem
    assert joint_state_problem(NAMES, [1.0, 2.0, 3.0], [], []) is not None          # a position-only robot


def test_positions_must_match_the_names():
    problem = joint_state_problem(NAMES, [1.0], [0.1, 0.2, 0.3], [])
    assert problem is not None and 'position' in problem


def test_efforts_that_are_there_must_match_the_names():
    problem = joint_state_problem(NAMES, [1.0, 2.0, 3.0], [0.1, 0.2, 0.3], [4.0])
    assert problem is not None and 'effort' in problem
