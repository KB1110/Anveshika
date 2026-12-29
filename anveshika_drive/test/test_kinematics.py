import math

from anveshika_drive.kinematics import (
    ACKERMANN, DIFFERENTIAL, DriveKinematics, integrate, OMNI)
import numpy as np
import pytest

K = DriveKinematics(0.50, 0.37, math.radians(45), 2.0)
STARTS = (np.zeros(4), np.full(4, 1.2), np.array([0.9, -0.9, -0.9, 0.9]))
FL, BL, FR, BR = range(4)


def command(mode, twist, start=STARTS[0]):
    twist = np.array(twist, float)
    shaped = K.shape(mode, K.is_spin(mode, twist), twist)
    angles, speeds = K.wheel_commands(mode, shaped, start)
    assert (np.abs(angles) <= math.pi / 2).all()
    np.testing.assert_allclose(K.body_motion(mode, angles, speeds), shaped, atol=1e-5)
    return shaped, angles, speeds


@pytest.mark.parametrize('start', STARTS)
def test_differential_keeps_the_wheels_straight(start):
    shaped, angles, speeds = command(DIFFERENTIAL, (0.2, 0.3, 0.5), start)
    np.testing.assert_allclose(shaped, (0.2, 0, 0.5))
    assert not angles.any()
    assert speeds[FL] == speeds[BL] < speeds[FR] == speeds[BR]


@pytest.mark.parametrize('start', STARTS)
@pytest.mark.parametrize('vx', [0.3, -0.3])
@pytest.mark.parametrize('wz', [0.4, -0.4, 5.0])
def test_ackermann_turns_front_and_back_opposite(start, vx, wz):
    shaped, angles, speeds = command(ACKERMANN, (vx, 0.2, wz), start)
    assert shaped[1] == 0
    np.testing.assert_allclose(angles[[FL, FR]], -angles[[BL, BR]])
    assert np.sign(angles[FL]) == np.sign(angles[FR]) == np.sign(vx * wz)
    assert np.abs(angles).max() <= math.radians(45) + 1e-9
    assert (np.sign(speeds) == np.sign(vx)).all()


@pytest.mark.parametrize('start', STARTS)
@pytest.mark.parametrize('direction', range(0, 360, 15))
def test_omni_keeps_the_wheels_parallel_and_does_not_rotate(start, direction):
    a = math.radians(direction)
    shaped, angles, speeds = command(OMNI, (0.3 * math.cos(a), 0.3 * math.sin(a), 0.7), start)
    assert shaped[2] == 0
    np.testing.assert_allclose(angles, angles[0])
    np.testing.assert_allclose(speeds, speeds[0])


@pytest.mark.parametrize('wz', [0.8, -0.8])
def test_spinning_in_place_is_the_same_x_in_ackermann_and_omni(wz):
    _, angles, speeds = command(ACKERMANN, (0, 0, wz))
    _, omni_angles, omni_speeds = command(OMNI, (0, 0, wz))
    np.testing.assert_allclose(angles, omni_angles)
    np.testing.assert_allclose(speeds, omni_speeds)
    x = math.atan2(0.25, 0.185)
    np.testing.assert_allclose(angles, (-x, x, x, -x))


def test_reversing_in_omni_does_not_turn_the_wheels():
    _, angles, speeds = command(OMNI, (-0.3, 0, 0))
    np.testing.assert_allclose(angles, 0, atol=1e-9)
    np.testing.assert_allclose(speeds, -0.3)


def test_stopping_holds_the_angles():
    angles, speeds = K.wheel_commands(OMNI, np.zeros(3), STARTS[2])
    np.testing.assert_allclose(angles, STARTS[2])
    assert not speeds.any()


@pytest.mark.parametrize('mode', [DIFFERENTIAL, ACKERMANN, OMNI])
def test_limit_scales_the_whole_twist(mode):
    twist = K.shape(mode, False, np.array([1.0, 0.5, 2.0]))
    limited = K.limit(mode, twist, 0.5)
    _, speeds = K.wheel_commands(mode, limited, np.zeros(4))
    assert np.abs(speeds).max() == pytest.approx(0.5)
    np.testing.assert_allclose(limited * twist[0], twist * limited[0])
    np.testing.assert_allclose(K.limit(mode, np.zeros(3), 0.5), 0)


def test_integrating_a_full_circle_returns_to_the_start():
    pose = np.zeros(3)
    for _ in range(1000):
        pose = integrate(pose, (0.001, 0.0, 2 * math.pi / 1000))
    np.testing.assert_allclose(pose, 0, atol=1e-6)
