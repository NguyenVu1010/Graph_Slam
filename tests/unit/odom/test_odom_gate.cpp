// ADR-035: chi-square gate of a wheel delta against the LiDAR relative motion
// (docs/derivations/wheel_odom.md section 7). Known answers with diagonal covariances.
#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "mss/common/lie.hpp"
#include "mss/common/types.hpp"
#include "mss/odom/odom_gate.hpp"

#include "alloc_counter.hpp"

namespace mss::odom {
namespace {

using common::Mat6;
using common::OdomDelta;
using common::Pose;
using common::Timestamp;
using common::Vec3;
using common::Vec6;

constexpr double kTol = 1e-9;

OdomDelta forward_delta(double x_m, double span_s) {
  OdomDelta d;
  d.t0 = Timestamp{0};
  d.t1 = Timestamp{static_cast<std::int64_t>(std::llround(span_s * 1e9))};
  d.T_b0_b1.p = Vec3(x_m, 0.0, 0.0);
  return d;
}

Pose translation(double x, double y, double z) {
  Pose T;
  T.p = Vec3(x, y, z);
  return T;
}

TEST(OdomGate, ConsistentMotionIsZero) {
  const OdomDelta d = forward_delta(1.0, 1.0);
  const OdomGateResult g = odom_lidar_chi2(d, d.T_b0_b1, Mat6::Identity() * 0.01, Pose{}, 0.0);
  ASSERT_TRUE(g.evaluated);
  EXPECT_NEAR(g.chi2, 0.0, kTol);
}

// r_x = 0.1 m, S_xx = 0.01 m^2 (odometry covariance zero): chi2 = 1.
TEST(OdomGate, ForwardOverReadKnownAnswer) {
  const OdomDelta d = forward_delta(1.0, 1.0);
  const OdomGateResult g =
      odom_lidar_chi2(d, translation(1.1, 0.0, 0.0), Mat6::Identity() * 0.01, Pose{}, 0.0);
  ASSERT_TRUE(g.evaluated);
  EXPECT_NEAR(g.chi2, 1.0, kTol);
}

// Odometry and LiDAR covariances add: 0.01 + 0.03 -> chi2 = 0.01 / 0.04.
TEST(OdomGate, CovariancesAdd) {
  OdomDelta d = forward_delta(1.0, 1.0);
  d.cov = Mat6::Identity() * 0.03;
  const OdomGateResult g =
      odom_lidar_chi2(d, translation(1.1, 0.0, 0.0), Mat6::Identity() * 0.01, Pose{}, 0.0);
  ASSERT_TRUE(g.evaluated);
  EXPECT_NEAR(g.chi2, 0.25, kTol);
}

// Yaw residual 0.1 rad with sigma 0.1 rad: chi2 = 1.
TEST(OdomGate, YawKnownAnswer) {
  OdomDelta d;
  d.t1 = Timestamp{1'000'000'000};
  Pose L;
  L.R = common::so3_exp(Vec3(0.0, 0.0, 0.1));
  const OdomGateResult g = odom_lidar_chi2(d, L, Mat6::Identity() * 0.01, Pose{}, 0.0);
  ASSERT_TRUE(g.evaluated);
  EXPECT_NEAR(g.chi2, 1.0, kTol);
}

// z, roll and pitch of o are not compared (the odometry covariance is singular there).
TEST(OdomGate, OutOfPlaneIgnored) {
  const OdomDelta d = forward_delta(1.0, 1.0);
  const OdomGateResult g =
      odom_lidar_chi2(d, translation(1.0, 0.0, 0.5), Mat6::Identity() * 0.01, Pose{}, 0.0);
  ASSERT_TRUE(g.evaluated);
  EXPECT_NEAR(g.chi2, 0.0, kTol);
}

// Keyframe-time mismatch: 1 m over 1 s, 0.1 s offset -> +0.01 m^2 on x and y;
// r_x = 0.2 m, S_xx = 0.01 + 0.01 -> chi2 = 2.
TEST(OdomGate, TimeOffsetWidensKnownAnswer) {
  const OdomDelta d = forward_delta(1.0, 1.0);
  const OdomGateResult g =
      odom_lidar_chi2(d, translation(1.2, 0.0, 0.0), Mat6::Identity() * 0.01, Pose{}, 0.1);
  ASSERT_TRUE(g.evaluated);
  EXPECT_NEAR(g.chi2, 2.0, kTol);
}

// A residual of 0.1 m along x of o (non-identity T_b_o), covariance diagonal in o: chi2 = 1.
TEST(OdomGate, ExtrinsicMovesToOdometryFrame) {
  const Pose T_b_o{common::so3_exp(Vec3(0.1, -0.2, 0.3)), Vec3(0.15, -0.05, 0.10)};
  Pose T_o0_o1;
  T_o0_o1.R = common::so3_exp(Vec3(0.0, 0.0, 0.3));
  T_o0_o1.p = Vec3(1.0, 0.2, 0.0);
  OdomDelta d;
  d.t1 = Timestamp{1'000'000'000};
  d.T_b0_b1 = T_b_o * T_o0_o1 * T_b_o.inverse();
  Vec6 delta = Vec6::Zero();
  delta(0) = 0.1;
  const Pose L = T_b_o * (T_o0_o1 * common::se3_exp(delta)) * T_b_o.inverse();
  const Mat6 cov_b = common::transform_covariance(Mat6::Identity() * 0.01, T_b_o);
  const OdomGateResult g = odom_lidar_chi2(d, L, cov_b, T_b_o, 0.0);
  ASSERT_TRUE(g.evaluated);
  EXPECT_NEAR(g.chi2, 1.0, 1e-8);
}

TEST(OdomGate, NotEvaluatedWithoutEvidence) {
  const OdomDelta d = forward_delta(1.0, 1.0);
  const Pose L = translation(1.1, 0.0, 0.0);
  EXPECT_FALSE(odom_lidar_chi2(d, L, Mat6::Zero(), Pose{}, 0.0).evaluated);  // S singular
  Mat6 bad = Mat6::Identity();
  bad(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(odom_lidar_chi2(d, L, bad, Pose{}, 0.0).evaluated);
  EXPECT_FALSE(odom_lidar_chi2(d, L, Mat6::Identity(), Pose{}, std::nan("")).evaluated);
}

TEST(OdomGate, NoAllocation) {
  const OdomDelta d = forward_delta(1.0, 1.0);
  const Pose L = translation(1.1, 0.05, 0.0);
  double sum = 0.0;
  AllocCounter::reset();
  {
    const EigenMallocGuard guard;
    for (int n = 0; n < 100; ++n) {
      sum += odom_lidar_chi2(d, L, Mat6::Identity() * 0.01, Pose{}, 0.01).chi2;
    }
  }
  EXPECT_EQ(AllocCounter::count(), 0U);
  EXPECT_GT(sum, 0.0);
}

}  // namespace
}  // namespace mss::odom
