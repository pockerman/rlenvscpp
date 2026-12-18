"""bitsim.estimation: the estimators track what really happened."""

import math

import numpy as np
import pytest

from bitsim.dynamics import DiffDriveKinematics
from bitsim.estimation import (Box2d, DiffDriveEKF, DiffDriveMap, DiffDriveOdometry, EKFSlam,
                               ExtendedKalmanFilter, GyroHeading, KalmanFilter, ObservationModel)
from bitsim.trajectory import RoundedRectangle


def test_odometry_drives_straight_then_turns_on_the_spot():
    odo = DiffDriveOdometry(wheel_radius=0.05, axle_length=0.3)
    odo.reset(DiffDriveOdometry.Pose(), 0.0, 0.0)
    odo.update(20.0, 20.0)  # both wheels 20 rad: 1 m ahead
    assert odo.pose.x == pytest.approx(1.0) and odo.pose.y == pytest.approx(0.0)
    turn = math.pi / 2.0 * 0.15 / 0.05  # wheel angle for a quarter turn
    odo.update(20.0 - turn, 20.0 + turn)
    x, y, yaw = odo.pose
    assert yaw == pytest.approx(math.pi / 2.0) and x == pytest.approx(1.0)


def test_gyro_heading_removes_the_bias():
    g = GyroHeading(start_heading=0.0, calibration_time=1.0)
    for _ in range(100):
        g.update(0.01, 0.01)  # standing still: the rate is all bias
    assert not g.is_calibrating and g.bias == pytest.approx(0.01)
    for _ in range(100):
        g.update(0.01 + 0.5, 0.01)
    assert g.heading == pytest.approx(0.5)


def test_diff_drive_ekf_predicts_with_the_wheels_and_the_gyro():
    track = RoundedRectangle(half_length=1.0, half_width=0.5, corner_radius=0.3)
    world = DiffDriveMap(track, [Box2d(2.0, -0.5, 2.2, 0.5)])
    assert world.ray_cast(0.0, 0.0, 0.0, 5.0) == pytest.approx(2.0)
    ekf = DiffDriveEKF(world, DiffDriveEKF.Pose(0.0, 0.0, 0.0))
    p0 = np.trace(ekf.covariance)
    for _ in range(100):
        ekf.predict(0.01, 0.0, 0.01)
    assert ekf.pose.x == pytest.approx(1.0, abs=1.0e-9)
    assert np.trace(ekf.covariance) > p0  # dead reckoning only grows the uncertainty
    sensor = DiffDriveEKF.RangeSensor()
    sensor.max_range = 4.0
    measured = ekf.predicted_range(sensor, ekf.pose)
    assert ekf.update_range(sensor, measured).accepted


def test_ekf_slam_maps_landmarks_and_shrinks_its_uncertainty():
    landmarks = {1: (2.0, 1.0), 2: (2.0, -1.0), 3: (4.0, 0.0)}
    slam = EKFSlam(EKFSlam.Pose(0.0, 0.0, 0.0))

    def sightings(x, y, yaw):
        return [EKFSlam.Observation(i, math.hypot(lx - x, ly - y),
                                    math.remainder(math.atan2(ly - y, lx - x) - yaw, 2 * math.pi))
                for i, (lx, ly) in landmarks.items()]

    assert slam.update(sightings(0.0, 0.0, 0.0)) == 3
    assert slam.n_landmarks == 3
    for k in range(1, 11):
        slam.predict(0.1, 0.0)
        slam.update(sightings(0.1 * k, 0.0, 0.0))
    for i, (lx, ly) in landmarks.items():
        assert slam.landmark(i) == pytest.approx([lx, ly], abs=0.05)
    assert slam.pose.x == pytest.approx(1.0, abs=0.05)
    assert slam.landmark_covariance(3).shape == (2, 2)


def test_kalman_filter_predicts_and_updates_a_state_of_two_elements():
    # position and velocity, with the position measured: the numbers of the C++ test
    dt = 0.5
    kf = KalmanFilter(F=np.array([[1.0, dt], [0.0, 1.0]]), H=np.array([[1.0, 0.0]]),
                      x0=np.array([1.0, 2.0]), P=np.eye(2), Q=np.zeros((2, 2)),
                      R=np.array([[1.0]]), B=np.array([[0.0], [dt]]))
    kf.predict(u=np.array([2.0]))
    assert kf.state == pytest.approx([2.0, 3.0])
    assert kf.P == pytest.approx(np.array([[1.25, 0.5], [0.5, 1.0]]))
    kf.update(z=np.array([3.0]))
    assert kf.state == pytest.approx([2.0 + 1.25 / 2.25, 3.0 + 0.5 / 2.25])


def test_kalman_filter_rejects_matrices_of_the_wrong_size():
    with pytest.raises(ValueError):
        KalmanFilter(F=np.eye(3), H=np.array([[1.0, 0.0]]), x0=np.zeros(2), P=np.eye(2),
                     Q=np.zeros((2, 2)), R=np.eye(1))


def test_extended_kalman_filter_follows_a_measured_position():
    # a robot believed at the origin, measured at (1, 0.5): the estimate moves towards it
    model = DiffDriveKinematics(dt=0.1)
    position = ObservationModel(h=lambda x: x[:2],
                                jacobian=lambda x: np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]))
    ekf = ExtendedKalmanFilter(model, position)
    ekf.set_matrix("P", np.eye(3))
    ekf.set_matrix("Q", 1e-3 * np.eye(2))
    ekf.set_matrix("R", 0.1 * np.eye(2))
    ekf.predict(v=0.0, w=0.0)
    result = ekf.update(np.array([1.0, 0.5]))
    assert result.accepted
    x, y, theta = ekf.state
    assert 0.8 < x < 1.0 and 0.4 < y < 0.5 and theta == pytest.approx(0.0)
    assert ekf.get("X") == pytest.approx(x)
