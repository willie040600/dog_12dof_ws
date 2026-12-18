import math
import statistics

from pytest import approx

from robot_dog_navigation.footprint_math import quat_to_rpy, rpy_to_quat
from robot_dog_navigation.odom_drift_math import wrap
from robot_dog_navigation.sensor_noise_math import NoiseConfig, SensorNoise

OFF = dict(gyro_noise=0, gyro_bias_walk=0, tilt_noise=0, joint_position_noise=0, joint_velocity_noise=0, joint_effort_noise=0)
ZERO = NoiseConfig(gyro_bias_sigma=0, **OFF)
BIAS_ONLY = NoiseConfig(**OFF)                      # only the starting gyro bias (default sigma)
LEVEL = rpy_to_quat(0.0, 0.0, 0.0)


def test_zero_noise_is_the_identity():
    sn = SensorNoise(ZERO)
    q = rpy_to_quat(0.1, -0.2, 0.7)
    for i in range(5):
        out_q, out_g = sn.imu(i * 0.02, q, (0.1, -0.2, 0.3))
        assert quat_to_rpy(*out_q) == approx(quat_to_rpy(*q), abs=1e-12)
        assert out_g == (0.1, -0.2, 0.3)
    assert sn.joints([0.1, 0.2], [1.0, -1.0]) == ([0.1, 0.2], [1.0, -1.0])
    assert sn.efforts([0.5, -3.0]) == [0.5, -3.0]


def test_same_seed_same_noise():
    def run(seed):
        sn = SensorNoise(NoiseConfig(seed=seed))
        return [sn.imu(i * 0.02, LEVEL, (0.0, 0.0, 0.0)) for i in range(200)], sn.joints([0.0] * 12, [0.0] * 12)

    assert run(1) == run(1)
    assert run(2) != run(1)


def test_yaw_error_integrates_the_gyro_error():
    sn = SensorNoise(BIAS_ONLY)
    assert sn.bias != 0.0
    for i in range(2501):                              # the first call only starts the clock: 2500 steps of 0.02 s = 50 s
        out_q, out_g = sn.imu(i * 0.02, LEVEL, (0.0, 0.0, 0.0))
    assert quat_to_rpy(*out_q)[2] == approx(wrap(sn.bias * 50.0), abs=1e-6)
    assert out_g[2] == approx(sn.bias)


def test_tilt_noise_leaves_yaw_alone():
    sn = SensorNoise(NoiseConfig(gyro_bias_sigma=0, **{**OFF, 'tilt_noise': 0.005}))
    q = rpy_to_quat(0.0, 0.0, 0.3)
    rolls, pitches = [], []
    for i in range(2000):
        roll, pitch, yaw = quat_to_rpy(*sn.imu(i * 0.02, q, (0.0, 0.0, 0.0))[0])
        rolls.append(roll)
        pitches.append(pitch)
        assert yaw == approx(0.3, abs=1e-9)
    assert statistics.pstdev(rolls) == approx(0.005, rel=0.15)
    assert statistics.pstdev(pitches) == approx(0.005, rel=0.15)


def test_yaw_is_wrapped():
    sn = SensorNoise(ZERO)
    sn.bias = 1.0                                       # 1 rad/s of pure bias: 5 rad of yaw error after 5 s
    for i in range(251):
        out_q, _ = sn.imu(i * 0.02, LEVEL, (0.0, 0.0, 0.0))
        yaw = quat_to_rpy(*out_q)[2]
        assert -math.pi < yaw <= math.pi
        assert math.sqrt(sum(c * c for c in out_q)) == approx(1.0, abs=1e-12)
    assert yaw == approx(5.0 - 2 * math.pi, abs=1e-9)


def test_bad_time_steps():
    sn = SensorNoise(BIAS_ONLY)
    for i in range(11):
        sn.imu(i * 0.02, LEVEL, (0.0, 0.0, 0.0))
    t_last, error = 10 * 0.02, sn.yaw_error
    sn.imu(t_last, LEVEL, (0.0, 0.0, 0.0))             # same stamp: ignored
    sn.imu(t_last - 0.1, LEVEL, (0.0, 0.0, 0.0))       # a little out of order: ignored
    assert sn.yaw_error == error
    sn.imu(t_last + 0.02, LEVEL, (0.0, 0.0, 0.0))      # the clock is still t_last
    assert sn.yaw_error == approx(error + sn.bias * 0.02)
    error = sn.yaw_error
    sn.imu(t_last + 10.0, LEVEL, (0.0, 0.0, 0.0))      # a pause: nothing to integrate
    assert sn.yaw_error == error
    sn.imu(t_last + 10.0 + 0.02, LEVEL, (0.0, 0.0, 0.0))
    assert sn.yaw_error == approx(error + sn.bias * 0.02)
    error = sn.yaw_error
    sn.imu(1.0, LEVEL, (0.0, 0.0, 0.0))                # the simulator restarted: the clock starts over, the error stays
    assert sn.yaw_error == error
    sn.imu(1.02, LEVEL, (0.0, 0.0, 0.0))
    assert sn.yaw_error == approx(error + sn.bias * 0.02)


def test_joint_noise():
    sn = SensorNoise(NoiseConfig(gyro_bias_sigma=0, **{**OFF, 'joint_position_noise': 0.002, 'joint_velocity_noise': 0.05}))
    positions, velocities = [], []
    for _ in range(2000):
        p, v = sn.joints([0.0], [0.0])
        positions.append(p[0])
        velocities.append(v[0])
    assert statistics.pstdev(positions) == approx(0.002, rel=0.15)
    assert statistics.pstdev(velocities) == approx(0.05, rel=0.15)


def test_effort_noise():
    sn = SensorNoise(NoiseConfig(gyro_bias_sigma=0, **{**OFF, 'joint_effort_noise': 0.3}))
    efforts = [sn.efforts([2.0])[0] for _ in range(2000)]
    assert statistics.mean(efforts) == approx(2.0, abs=0.03)
    assert statistics.pstdev(efforts) == approx(0.3, rel=0.15)


def test_effort_noise_does_not_change_position_and_velocity_noise():
    """The same seed gives the same position and velocity noise whether or not efforts are read between messages (separate stream)."""
    a, b = SensorNoise(NoiseConfig(gyro_bias_sigma=0)), SensorNoise(NoiseConfig(gyro_bias_sigma=0))
    out_a = [a.joints([0.0, 1.0], [0.0, 1.0]) for _ in range(5)]
    out_b = []
    for _ in range(5):
        out_b.append(b.joints([0.0, 1.0], [0.0, 1.0]))
        b.efforts([1.0, 2.0])
    assert out_a == out_b


def test_imu_noise_does_not_depend_on_when_the_joint_messages_arrive():
    """/imu and /joint_states are separate topics: the order their callbacks run in changes from run to run. The same seed must
    still give the same IMU noise (and the same joint noise) whatever happens in between."""
    q, g = rpy_to_quat(0.1, -0.2, 0.7), (0.1, -0.2, 0.3)
    a, b = SensorNoise(NoiseConfig()), SensorNoise(NoiseConfig())
    imu_a, imu_b, joints_a, joints_b = [], [], [], []
    for i in range(20):
        imu_a.append(a.imu(i * 0.02, q, g))
        joints_a.append(a.joints([0.0, 1.0], [0.0, 1.0]))
    for i in range(20):
        for _ in range(i % 3):                                       # a different number of joint messages before each IMU message
            joints_b.append(b.joints([0.0, 1.0], [0.0, 1.0]))
        imu_b.append(b.imu(i * 0.02, q, g))
    assert imu_a == imu_b
    assert joints_a[:len(joints_b)] == joints_b                      # and the joint noise is the same sequence, however it is interleaved
    assert b.bias == a.bias
