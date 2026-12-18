#ifndef BITSIM_ESTIMATION_EKF_SLAM_H
#define BITSIM_ESTIMATION_EKF_SLAM_H

#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/extended_kalman_filter.h"

#include <array>
#include <map>
#include <string>
#include <vector>

namespace bitsim
{
namespace estimation
{

/**
 * @class SlamState
 * @brief The state of EKFSlam: the robot's pose (x, y, yaw) followed by the position (x, y) of
 * every landmark mapped so far. It grows by two values with each new landmark.
 */
class SlamState
{
  public:
    SlamState() : v_(DynVec<real_t>::Zero(3)) {}

    DynVec<real_t> as_vector() const { return v_; }
    index_t size() const noexcept { return v_.size(); }
    real_t &operator[](index_t i) { return v_[i]; }
    real_t operator[](index_t i) const { return v_[i]; }

    ///
    /// @brief The pose by name: "x", "y" or "yaw"
    ///
    real_t get(const std::string &name) const;

    ///
    /// @brief Add a correction, as ExtendedKalmanFilter::update does
    ///
    template <typename Derived> SlamState &operator+=(const Eigen::MatrixBase<Derived> &dx)
    {
        v_ += dx;
        return *this;
    }

    ///
    /// @brief Add a landmark at (x, y) at the end of the state
    ///
    void append(real_t x, real_t y);

  private:
    DynVec<real_t> v_;
};

/**
 * @class SlamMotionModel
 * @brief The motion model of EKFSlam: odometry moves the robot and leaves the landmarks where
 * they are.
 *
 * Over a step the robot drives distance d and turns by \f$\Delta\psi\f$:
 *
 * \f[
 * x' = x + d \cos(\psi + \Delta\psi / 2), \quad y' = y + d \sin(\psi + \Delta\psi / 2), \quad
 * \psi' = \psi + \Delta\psi
 * \f]
 *
 * The process noise is (error in d, error in \f$\Delta\psi\f$); F and L, the Jacobians with
 * respect to the state and to that noise, are as large as the whole state.
 */
class SlamMotionModel
{
  public:
    using state_type = SlamState;
    using matrix_type = DynMat<real_t>;

    struct Input
    {
        real_t distance{0.0}; ///< driven over the step [m]
        real_t turn{0.0};     ///< turned over the step [rad]
    };
    using input_type = Input;

    ///
    /// @brief Move the robot by one step, and work out F and L at the state before it
    ///
    state_type &evaluate(const Input &input);

    state_type &get_state() { return state_; }
    const state_type &get_state() const { return state_; }
    real_t get_state_property(const std::string &name) const { return state_.get(name); }
    const matrix_type &get_matrix(const std::string &name) const;

  private:
    state_type state_;
    matrix_type f_;
    matrix_type l_;
};

/**
 * @class EKFSlam
 * @brief Simultaneous localisation and mapping with an extended Kalman filter: a robot works
 * out where it is and where the landmarks around it are, at the same time, from odometry and
 * range-and-bearing sightings of the landmarks.
 *
 * Odometry alone drifts: every step adds a little error, and nothing takes it out. A landmark
 * the robot sees is a fixed point it can measure itself against, but only if it knows where the
 * landmark is, which it can only work out from where it thinks it is itself. EKF-SLAM keeps both
 * in one state, (x, y, yaw, m1x, m1y, m2x, m2y, ...), with one covariance over all of it. That
 * covariance holds how the errors of the robot and of every landmark are tied together, and that
 * is what makes it work: when the robot sees again a landmark it mapped long ago, the correction
 * reaches its own pose and every landmark correlated with it. This is *loop closure*.
 *
 * - predict() moves the robot with the odometry, see SlamMotionModel;
 * - update() takes sightings of landmarks, each a range and a bearing from the robot. A landmark
 *   seen for the first time is added to the state, where the sighting puts it, with a covariance
 *   that ties it to the robot's; a landmark seen before corrects the whole state, through the
 *   gate of ExtendedKalmanFilter.
 *
 * With update() every landmark has an id, as a fiducial marker does, so the filter knows which
 * landmark each sighting is of. Without ids it has to work that out itself, *data association*,
 * and update_unknown() does: it scores every sighting against every landmark by the squared
 * Mahalanobis distance of the innovation, \f$d^2 = \nu^T S^{-1} \nu\f$, which measures the
 * difference between what was seen and what was expected against how uncertain both are. Then
 *
 * - it pairs sightings and landmarks greedily, the smallest \f$d^2\f$ first, if it is within
 *   Association::match_gate, each landmark with at most one sighting of a scan: two posts seen at
 *   once are two posts;
 * - a sighting left over that is beyond Association::new_gate from every landmark is a new
 *   landmark, and gets the next free id;
 * - one in between could be either, and is not used: a doubtful sighting is cheaper to drop than
 *   to believe.
 *
 * A pairing is final: a wrong one moves the robot and the map to agree with it, and the filter
 * cannot take it back. That is why the gate measures against the uncertainty and not in metres:
 * the same 20 cm is a good match far from the start and a bad one next to it.
 *
 * The map's frame is the robot's start: its first pose is known exactly, so the uncertainty grows
 * from there.
 *
 * The state, and so the work of each step, grows with the number of landmarks: predict and update
 * cost \f$O(n^3)\f$ here for n values in the state. That is fine for tens of landmarks; large maps
 * need sparser methods.
 */
class EKFSlam
{
  public:
    struct Parameters
    {
        real_t distance_noise{0.05}; ///< of the odometry's distance [m per square root of m]
        real_t turn_noise{0.05};     ///< of its turn [rad per square root of rad turned]
        real_t turn_drift{0.02};     ///< of its turn while driving [rad per square root of m]
        real_t range_noise{0.05};    ///< of a sighting's range [m]
        real_t bearing_noise{0.02};  ///< of its bearing [rad]
        real_t gate{13.8};           ///< on the squared Mahalanobis distance of a re-sighting
    };

    struct Pose
    {
        real_t x{0.0};
        real_t y{0.0};
        real_t yaw{0.0};
    };

    ///
    /// @brief A sighting of a landmark: which one, and where it is from the robot
    ///
    struct Observation
    {
        uint_t id{0};
        real_t range{0.0};   ///< [m]
        real_t bearing{0.0}; ///< from straight ahead, positive to the left [rad]
    };

    ///
    /// @brief A sighting with no id: where something is from the robot, but not which landmark
    ///
    struct Sighting
    {
        real_t range{0.0};   ///< [m]
        real_t bearing{0.0}; ///< from straight ahead, positive to the left [rad]
    };

    ///
    /// @brief How update_unknown() associates, on the squared Mahalanobis distance. The defaults
    /// are the 99 % point of the chi-squared distribution with 2 degrees of freedom, and the
    /// distance that a sighting of a mapped landmark is beyond once in about 270 000 times
    ///
    struct Association
    {
        real_t match_gate{9.21}; ///< within this, a sighting can be of the landmark
        real_t new_gate{25.0};   ///< beyond this from every landmark, a sighting is a new one
    };

    ///
    /// @brief What update_unknown() did with each sighting of a scan
    ///
    struct AssociationResult
    {
        enum class Kind
        {
            matched,  ///< of a mapped landmark, and used to correct the state
            added,    ///< of a new landmark, added to the map
            discarded ///< too far to be a mapped landmark, too close to be sure it is a new one
        };
        std::vector<Kind> kinds; ///< one for each sighting, in the order given
        std::vector<uint_t> ids; ///< the landmark of each; for a discarded one, unspecified
        uint_t n_matched{0};
        uint_t n_added{0};
        uint_t n_discarded{0};
    };

    ///
    /// @param start The robot's first pose, the origin of the map's frame
    /// @param parameters The noises of the odometry and the sightings, and the gate
    ///
    EKFSlam(const Pose &start, const Parameters &parameters);

    EKFSlam(const EKFSlam &) = delete;
    EKFSlam &operator=(const EKFSlam &) = delete;

    ///
    /// @brief Move the robot with the odometry of one step: it drove distance [m] and turned by
    /// turn [rad]
    ///
    void predict(real_t distance, real_t turn);

    ///
    /// @brief Correct with sightings taken at the same time. Returns how many were used: added
    /// as new landmarks, or accepted by the gate
    ///
    uint_t update(const std::vector<Observation> &sightings);

    ///
    /// @brief Correct with sightings taken at the same time whose landmarks are not known: work
    /// out which landmark each is of, or whether it is a new one, see the class. Do not mix with
    /// update() on the same filter unless the ids cannot collide: new landmarks take the next id
    /// after the largest in the map
    ///
    AssociationResult update_unknown(const std::vector<Sighting> &sightings);
    AssociationResult update_unknown(const std::vector<Sighting> &sightings,
                                     const Association &association);

    ///
    /// @brief The squared Mahalanobis distance of a sighting from landmark id: how many variances
    /// of the innovation apart what was seen and what the estimate expects are
    ///
    real_t mahalanobis(uint_t id, const Sighting &sighting) const;

    Pose pose() const;

    ///
    /// @brief The 3 x 3 covariance of (x, y, yaw)
    ///
    DynMat<real_t> pose_covariance() const;

    uint_t n_landmarks() const noexcept { return static_cast<uint_t>(order_.size()); }
    bool has_landmark(uint_t id) const { return index_.count(id) > 0; }

    ///
    /// @brief The ids of the landmarks, in the order they were mapped
    ///
    const std::vector<uint_t> &landmark_ids() const noexcept { return order_; }

    ///
    /// @brief Where landmark id is [m]
    ///
    std::array<real_t, 2> landmark(uint_t id) const;

    ///
    /// @brief The 2 x 2 covariance of landmark id
    ///
    DynMat<real_t> landmark_covariance(uint_t id) const;

    ///
    /// @brief The covariance of the whole state
    ///
    const DynMat<real_t> &covariance() const { return ekf_["P"]; }

    ///
    /// @brief How many re-sightings the gate turned away
    ///
    uint_t n_rejected() const noexcept { return n_rejected_; }

    const Parameters &parameters() const noexcept { return p_; }

  private:
    index_t offset_(uint_t id) const;
    void add_landmark_(const Observation &sighting);

    Parameters p_;
    SlamMotionModel model_;
    ExtendedKalmanFilter<SlamMotionModel> ekf_;
    std::map<uint_t, index_t> index_; ///< id -> where its x is in the state
    std::vector<uint_t> order_;
    uint_t n_rejected_{0};
};

} // namespace estimation
} // namespace bitsim

#endif // BITSIM_ESTIMATION_EKF_SLAM_H
