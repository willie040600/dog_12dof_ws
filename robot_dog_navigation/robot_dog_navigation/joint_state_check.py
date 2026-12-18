"""Is a /joint_states message consistent: as many positions, velocities (and efforts, when sent) as joint names?

Used by sensor_noise_node (nothing to add noise to otherwise) and leg_odom_node (a dict built with zip() from arrays of
different lengths silently drops joints, which would then be reported as 'missing').
"""


def joint_state_problem(names, position, velocity, effort):
    """None when the message is usable, else a sentence saying what is wrong. An empty effort array is fine here
    (a robot without torque sensing): the leg odometry has its own warning for that."""
    n = len(names)
    if len(position) != n:
        return 'position has %d values for %d joint names' % (len(position), n)
    if len(velocity) != n:
        return 'velocity has %d values for %d joint names' % (len(velocity), n)
    if len(effort) not in (0, n):
        return 'effort has %d values for %d joint names' % (len(effort), n)
    return None
