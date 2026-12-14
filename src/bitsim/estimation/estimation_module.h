#ifndef BITSIM_ESTIMATION_ESTIMATION_MODULE_H
#define BITSIM_ESTIMATION_ESTIMATION_MODULE_H

/**
 * @defgroup bitsim_estimation bitsim::estimation
 * @brief What a robot can work out about itself from its sensors.
 *
 * Among others: DiffDriveOdometry, the pose from the wheel encoders; GyroHeading, the heading from
 * a gyroscope; KalmanFilter and ExtendedKalmanFilter; DiffDriveEKF, which fuses every sensor of a
 * differential drive robot; EKFSlam; ParticleFilter, for beliefs no Gaussian can hold; and, for a
 * magnetometer, MagnetometerCalibration, which finds and takes off the hard and soft iron of the
 * robot it is on, with magnetic_heading() and tilt_compensated_heading(), the heading from its
 * readings.
 */

#endif // BITSIM_ESTIMATION_ESTIMATION_MODULE_H
