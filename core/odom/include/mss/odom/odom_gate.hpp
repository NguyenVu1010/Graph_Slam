#pragma once

#include "mss/common/types.hpp"

// Chi-square consistency check of a wheel-odometry delta against the LiDAR relative motion of
// the same keyframe pair (ADR-035, docs/derivations/wheel_odom.md section 7). No GTSAM.
//
// Conventions: T_a_b maps points from b to a; right perturbation T <- T * Exp(xi) with
// xi = [rho, phi] (m, rad). No heap allocation, no logging, no exceptions.
namespace mss::odom {

struct OdomGateResult {
  double chi2 = 0.0;       // Mahalanobis distance squared, 3 DoF (x, y, yaw of o)
  bool evaluated = false;  // false: inputs non-finite or S not positive definite (no evidence)
};

// Residual r = Log(Z^-1 L), Z = odom.T_b0_b1 (wheel), L = T_bi_bj_lidar (front end), both body
// frame b. To first order (Z = Z^ Exp(e_z), L = L^ Exp(e_l), r^ small):
//   r ~ r^ + e_l - Ad(E^-1) e_z,  E = Z^-1 L,  S_b = lidar_cov + Ad(E^-1) odom.cov Ad(E^-1)^T.
// Both are moved to the odometry frame o (r_o = Ad(T_b_o^-1) r_b, S_o likewise) and only the
// planar part [rho_x, rho_y, phi_z] of o is kept (odom.cov is singular out of the plane).
// The keyframe-time mismatch of the wheel delta (`time_offset_s` = |t0 - t_i| + |t1 - t_j|, s)
// adds (v dt)^2 to x and y and (omega dt)^2 to yaw, with v, omega the mean planar speed and yaw
// rate of the delta. chi2 = r_o^T S_o^-1 r_o.
// Units: m, rad, s. Tests: OdomGate.* (unit), WheelRobust.SlipGate* (component).
OdomGateResult odom_lidar_chi2(const common::OdomDelta& odom,
                               const common::Pose& T_bi_bj_lidar,
                               const common::PoseCovariance& lidar_cov,
                               const common::Pose& T_b_o,
                               double time_offset_s);

}  // namespace mss::odom
