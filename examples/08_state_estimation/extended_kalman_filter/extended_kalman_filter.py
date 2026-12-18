"""The extended Kalman filter of a differential drive robot that drives straight and turns.

The motion model is DiffDriveKinematics; the observation model measures the position (x, y) of
the robot. The filter runs for 150 s in steps of 0.5 s, turning by 45 degrees a second at steps
50, 100 and 150.

The Python version of extended_kalman_filter.cpp; it prints the same and writes the same
state.csv.

Usage: python extended_kalman_filter.py
"""

import math

import numpy as np

from bitsim.dynamics import DiffDriveKinematics
from bitsim.estimation import ExtendedKalmanFilter, ObservationModel

H = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])


def degrees_to_rad(degrees):
    return (degrees * math.pi) / 180.0


def rad_to_degrees(rad):
    return (rad * 180.0) / math.pi


def main():
    print("Starting example...")
    n_steps = 300
    time = 0.0
    dt = 0.5
    vt = 1.0  # [m/s], kept constant

    # the robot as it really moves, and the motion model of the filter, whose steps also work out
    # the Jacobians the filter needs
    exact_motion_model = DiffDriveKinematics(dt=dt)
    motion_model = DiffDriveKinematics(dt=dt)

    # the sensor measures the position: h(x) = (x, y), with H its Jacobian
    observation = ObservationModel(h=lambda x: H @ x, jacobian=lambda x: H)

    ekf = ExtendedKalmanFilter(motion_model, observation)
    ekf.set_matrix("P", np.eye(3))
    ekf.set_matrix("R", np.eye(2))
    ekf.set_matrix("Q", 0.001 * np.eye(2))

    with open("state.csv", "w") as csv:
        csv.write("#Time,X_true,Y_true,Theta_true,X,Y,Theta,\n")
        print(f"Starting simulation... {time:g}")
        for counter in range(n_steps):
            print(f"Simulation time: {time:g}")
            if counter == 50:
                w = degrees_to_rad(45.0)
            elif counter in (100, 150):
                w = degrees_to_rad(-45.0)
            else:
                w = 0.0

            exact_motion_model.step(v=vt, w=w)
            ekf.predict(v=vt, w=w)

            # the measurement is the position the motion model is at
            z = np.array([motion_model.x, motion_model.y])
            ekf.update(z)

            print(f"Position: {ekf.get('X'):g}, {ekf.get('Y'):g}")
            print(f"Orientation: (degrees){rad_to_degrees(ekf.get('Theta')):g}")
            print(f"V: {vt:g}, W: {w:g}")

            row = [time, exact_motion_model.x, exact_motion_model.y, exact_motion_model.theta,
                   motion_model.x, motion_model.y, motion_model.theta]
            csv.write(",".join(f"{x:g}" for x in row) + "\n")
            time += dt

    print("Finished example...")


if __name__ == "__main__":
    main()
