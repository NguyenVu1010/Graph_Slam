// Wheel-odometry robustness on the synthetic box world (known trajectory), each item with its
// flag off (previous behaviour) and on:
//  - ADR-035 wheel_odom.gate_enabled: wheel slip (the speed over-reads for a few seconds).
#include <cstdint>
#include <cstdio>
#include <string>

#include <gtest/gtest.h>

#include "pipeline_test_support.hpp"

namespace mss::pipeline::ct {
namespace {

struct WheelRun {
  Errors e;
  Estimator::Stats stats;
};

WheelRun run_case(const BoxWorldParams& p,
                  bool gnss,
                  const fs::path& data,
                  const fs::path& dir,
                  const std::string& extra_yaml,
                  const std::string& gnss_keys = "") {
  const Config cfg = box_config(p, gnss, true, dir, extra_yaml, gnss_keys);
  const ReplayResult r = replay(data, cfg);
  WheelRun out;
  out.e = trajectory_errors(p, r.estimates);
  out.stats = r.stats;
  return out;
}

// ADR-035. Box world, LiDAR + wheel (GNSS off); from 9 s to 13 s after the start the wheel
// speed over-reads by 0.5 m/s (2x the 0.5 m/s cruise: wheels spinning). The odometry factors
// of that window pull the graph along the circle; the gate drops them (the LiDAR observes the
// motion in the box). Known answer: no delta is gated without slip, and with slip the ATE comes
// back to the slip-free one.
TEST(WheelRobust, SlipGateKeepsAteOfCleanRun) {
  if (!kWithGtsam) {
    GTEST_SKIP() << "needs the GTSAM backend (wheel factor in the graph)";
  }
  const fs::path dir = test_dir();
  BoxWorldParams clean;
  BoxWorldParams slip = clean;
  slip.wheel_slip_start_s = 9.0;
  slip.wheel_slip_s = 4.0;
  slip.wheel_slip_extra_mps = 0.5;
  ASSERT_TRUE(test::write_box_dataset(dir / "clean", clean).is_ok());
  ASSERT_TRUE(test::write_box_dataset(dir / "slip", slip).is_ok());
  // Lines of the wheel_odom section, which box_overlay_yaml writes last.
  const std::string on = "      gate_enabled: true\n";
  const WheelRun clean_off = run_case(clean, false, dir / "clean", dir / "clean_off", "");
  const WheelRun clean_on = run_case(clean, false, dir / "clean", dir / "clean_on", on);
  const WheelRun slip_off = run_case(slip, false, dir / "slip", dir / "slip_off", "");
  const WheelRun slip_on = run_case(slip, false, dir / "slip", dir / "slip_on", on);
  const auto line = [](const char* name, const WheelRun& r) {
    std::printf("[ wheel slip ] %-9s ATE %.4f m, max yaw %.3f deg, %llu odom factors, %llu gated\n",
                name,
                r.e.ate_m,
                r.e.max_yaw_deg,
                static_cast<unsigned long long>(r.stats.n_odom_factors),
                static_cast<unsigned long long>(r.stats.n_odom_gated));
  };
  line("clean off", clean_off);
  line("clean on", clean_on);
  line("slip off", slip_off);
  line("slip on", slip_on);
  EXPECT_EQ(clean_off.stats.n_odom_gated, 0U);
  EXPECT_EQ(clean_on.stats.n_odom_gated, 0U);
  EXPECT_EQ(slip_off.stats.n_odom_gated, 0U);
  EXPECT_GT(slip_on.stats.n_odom_gated, 0U);
  EXPECT_EQ(clean_on.e.ate_m, clean_off.e.ate_m);  // nothing gated: the same graph
  EXPECT_LT(slip_on.e.ate_m, slip_off.e.ate_m);
  EXPECT_LT(slip_on.e.ate_m, 1.5 * clean_off.e.ate_m);
}

}  // namespace
}  // namespace mss::pipeline::ct
