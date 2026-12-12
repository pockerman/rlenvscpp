#include "bitsim/estimation/magnetometer_calibration.h"

#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <Eigen/QR>

#include <cmath>

namespace bitsim
{
namespace estimation
{

namespace
{
// The square root of a symmetric positive definite matrix, or nothing if it is not one
template <int N>
bool square_root(const Eigen::Matrix<real_t, N, N> &a, Eigen::Matrix<real_t, N, N> &root,
                 real_t &determinant)
{
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<real_t, N, N>> eigen(a);
    if (eigen.info() != Eigen::Success || !(eigen.eigenvalues().minCoeff() > 0.0))
    {
        return false;
    }
    root = eigen.eigenvectors() * eigen.eigenvalues().cwiseSqrt().asDiagonal() *
           eigen.eigenvectors().transpose();
    determinant = eigen.eigenvalues().prod();
    return true;
}
} // namespace

real_t magnetic_heading(const std::array<real_t, 3> &field)
{
    return std::atan2(-field[1], field[0]);
}

real_t tilt_compensated_heading(const std::array<real_t, 3> &field, real_t roll, real_t pitch)
{
    // the reading is R^T b for the body's R = Rz(psi) Ry(pitch) Rx(roll); turning it back by
    // Ry(pitch) Rx(roll) leaves Rz(psi)^T b, which is what a level body reads
    const real_t cr = std::cos(roll);
    const real_t sr = std::sin(roll);
    const real_t cp = std::cos(pitch);
    const real_t sp = std::sin(pitch);
    const real_t y = cr * field[1] - sr * field[2];
    const real_t z = sr * field[1] + cr * field[2];
    const real_t x = cp * field[0] + sp * z;
    return std::atan2(-y, x);
}

void MagnetometerCalibration::clear()
{
    readings_.clear();
    fitted_ = false;
    offset_ = {0.0, 0.0, 0.0};
    correction_ = RealMat3d::Identity();
    radius_ = 0.0;
}

bool MagnetometerCalibration::fit()
{
    fitted_ = false;
    const auto n = static_cast<Eigen::Index>(readings_.size());
    if (n < 9)
    {
        return false;
    }
    Eigen::MatrixXd d(n, 9);
    for (Eigen::Index i = 0; i < n; ++i)
    {
        const auto &b = readings_[static_cast<std::size_t>(i)];
        d.row(i) << b[0] * b[0], b[1] * b[1], b[2] * b[2], 2.0 * b[0] * b[1], 2.0 * b[0] * b[2],
            2.0 * b[1] * b[2], 2.0 * b[0], 2.0 * b[1], 2.0 * b[2];
    }
    const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(d);
    if (qr.rank() < 9)
    {
        return false; // the readings do not pin an ellipsoid down, such as all in one plane
    }
    const Eigen::VectorXd p = qr.solve(Eigen::VectorXd::Ones(n));
    RealMat3d m;
    m << p[0], p[3], p[4], p[3], p[1], p[5], p[4], p[5], p[2];
    const Eigen::Vector3d q(p[6], p[7], p[8]);
    const Eigen::FullPivLU<RealMat3d> lu(m);
    if (!lu.isInvertible())
    {
        return false;
    }
    const Eigen::Vector3d centre = -lu.solve(q);
    const real_t k = 1.0 + centre.dot(m * centre);
    if (!(k > 0.0))
    {
        return false;
    }
    RealMat3d root;
    real_t determinant = 0.0;
    if (!square_root<3>(m / k, root, determinant))
    {
        return false; // not an ellipsoid
    }
    radius_ = std::pow(determinant, -1.0 / 6.0);
    correction_ = radius_ * root;
    offset_ = {centre[0], centre[1], centre[2]};
    fitted_ = true;
    return true;
}

bool MagnetometerCalibration::fit_planar()
{
    fitted_ = false;
    const auto n = static_cast<Eigen::Index>(readings_.size());
    if (n < 5)
    {
        return false;
    }
    Eigen::MatrixXd d(n, 5);
    real_t z = 0.0;
    for (Eigen::Index i = 0; i < n; ++i)
    {
        const auto &b = readings_[static_cast<std::size_t>(i)];
        d.row(i) << b[0] * b[0], b[1] * b[1], 2.0 * b[0] * b[1], 2.0 * b[0], 2.0 * b[1];
        z += b[2];
    }
    const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(d);
    if (qr.rank() < 5)
    {
        return false;
    }
    const Eigen::VectorXd p = qr.solve(Eigen::VectorXd::Ones(n));
    Eigen::Matrix2d m;
    m << p[0], p[2], p[2], p[1];
    const Eigen::Vector2d q(p[3], p[4]);
    const Eigen::FullPivLU<Eigen::Matrix2d> lu(m);
    if (!lu.isInvertible())
    {
        return false;
    }
    const Eigen::Vector2d centre = -lu.solve(q);
    const real_t k = 1.0 + centre.dot(m * centre);
    if (!(k > 0.0))
    {
        return false;
    }
    Eigen::Matrix2d root;
    real_t determinant = 0.0;
    if (!square_root<2>(m / k, root, determinant))
    {
        return false; // not an ellipse
    }
    radius_ = std::pow(determinant, -1.0 / 4.0);
    correction_ = RealMat3d::Identity();
    correction_.topLeftCorner<2, 2>() = radius_ * root;
    offset_ = {centre[0], centre[1], z / static_cast<real_t>(n)};
    fitted_ = true;
    return true;
}

MagnetometerCalibration::Vector MagnetometerCalibration::apply(const Vector &reading) const
{
    if (!fitted_)
    {
        return reading;
    }
    const Eigen::Vector3d b(reading[0] - offset_[0], reading[1] - offset_[1],
                            reading[2] - offset_[2]);
    const Eigen::Vector3d c = correction_ * b;
    return {c[0], c[1], c[2]};
}

} // namespace estimation
} // namespace bitsim
