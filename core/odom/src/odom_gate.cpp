#include "mss/odom/odom_gate.hpp"

#include <array>
#include <cmath>

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include "mss/common/lie.hpp"
#include "mss/common/timestamp.hpp"

// Derivation: docs/derivations/wheel_odom.md section 7.
namespace mss::odom {
namespace {

// SE(3) tangent indices [rho_x, rho_y, phi_z] of the planar motion of o.
constexpr std::array<int, 3> kPlanarIdx = {0, 1, 5};

}  // namespace

OdomGateResult odom_lidar_chi2(const common::OdomDelta& odom,
                               const common::Pose& T_bi_bj_lidar,
                               const common::PoseCovariance& lidar_cov,
                               const common::Pose& T_b_o,
                               double time_offset_s) {
  OdomGateResult out;
  if (!odom.T_b0_b1.R.allFinite() || !odom.T_b0_b1.p.allFinite() || !odom.cov.allFinite() ||
      !T_bi_bj_lidar.R.allFinite() || !T_bi_bj_lidar.p.allFinite() || !lidar_cov.allFinite() ||
      !std::isfinite(time_offset_s)) {
    return out;
  }
  const common::Pose E = odom.T_b0_b1.inverse() * T_bi_bj_lidar;
  const common::Vec6 r_b = common::se3_log(E);
  const common::Mat6 A = common::se3_adj(E.inverse());
  const common::Mat6 S_b = lidar_cov + A * odom.cov * A.transpose();
  const common::Mat6 Ad_o_b = common::se3_adj(T_b_o.inverse());
  const common::Vec6 r_o6 = Ad_o_b * r_b;
  const common::Mat6 S_o6 = Ad_o_b * S_b * Ad_o_b.transpose();
  Eigen::Vector3d r_o;
  Eigen::Matrix3d S_o;
  for (int i = 0; i < 3; ++i) {
    r_o(i) = r_o6(kPlanarIdx[i]);
    for (int j = 0; j < 3; ++j) {
      S_o(i, j) = S_o6(kPlanarIdx[i], kPlanarIdx[j]);
    }
  }
  // Keyframe-time mismatch of the wheel delta: the motion over |dt| at the delta's mean rate.
  const double span_s = common::seconds_between(odom.t0, odom.t1);
  if (span_s > 0.0 && time_offset_s > 0.0) {
    const common::Pose T_o0_o1 = T_b_o.inverse() * odom.T_b0_b1 * T_b_o;
    const double v_mps = T_o0_o1.p.head<2>().norm() / span_s;
    const double w_radps = std::abs(common::so3_log(T_o0_o1.R).z()) / span_s;
    const double var_t_m2 = (v_mps * time_offset_s) * (v_mps * time_offset_s);
    const double var_r_rad2 = (w_radps * time_offset_s) * (w_radps * time_offset_s);
    S_o(0, 0) += var_t_m2;
    S_o(1, 1) += var_t_m2;
    S_o(2, 2) += var_r_rad2;
  }
  const Eigen::LLT<Eigen::Matrix3d> llt(0.5 * (S_o + S_o.transpose()));
  if (llt.info() != Eigen::Success) {
    return out;
  }
  const Eigen::Vector3d w = llt.matrixL().solve(r_o);
  out.chi2 = w.squaredNorm();
  out.evaluated = std::isfinite(out.chi2);
  return out;
}

}  // namespace mss::odom
