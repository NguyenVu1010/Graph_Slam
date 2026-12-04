// Wheel-odometry robustness on the synthetic box world (known trajectory), each item with its
// flag off (previous behaviour) and on:
//  - ADR-035 wheel_odom.gate_enabled: wheel slip (the speed over-reads for a few seconds).
//  - gnss.align_yaw_wheel_at_fix_time (gnss.md section 5.4): a slow wheel rate whose samples
//    fall at a varying phase of the GNSS fixes.
//  - ADR-036 wheel_odom.auto_disable_mismatch_chunks: an odometer whose scale is wrong by 2x.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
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

// The first track-yaw alignment's predicted yaw sigma and its T_e_w, and the odometer reading
// error at each fix against the true distance driven (box_path), relative to the first reading:
// max |error| over the fixes of the cruise (constant speed, from one second after the ramp).
class FixObserver : public detail::CoreObserver {
 public:
  explicit FixObserver(const BoxWorldParams& p) : p_(p) {}
  void on_alignment(Timestamp /*t*/,
                    const common::Pose& T_e_w,
                    double yaw_sigma_rad,
                    const gnss::GnssTrackYawAligner& /*track*/) override {
    if (n_alignments_++ == 0) {
      sigma_rad_ = yaw_sigma_rad;
      T_e_w_ = T_e_w;
    }
  }
  void on_track_readings(Timestamp t, const gnss::TrackYawReadings& readings) override {
    if (std::isnan(readings.wheel_odometer_m)) {
      return;
    }
    const double s_m = test::box_path(p_, t).s_m;
    if (!have_ref_) {
      have_ref_ = true;
      ref_reading_m_ = readings.wheel_odometer_m;
      ref_s_m_ = s_m;
      return;
    }
    const double tau_s = static_cast<double>(t.ns - p_.t0_ns) * 1e-9 - p_.static_s - p_.ramp_s;
    if (tau_s > 1.0) {
      const double err_m = (readings.wheel_odometer_m - ref_reading_m_) - (s_m - ref_s_m_);
      max_err_m_ = std::max(max_err_m_, std::abs(err_m));
      ++n_readings_;
    }
  }
  BoxWorldParams p_;
  int n_alignments_ = 0;
  double sigma_rad_ = std::numeric_limits<double>::quiet_NaN();
  common::Pose T_e_w_;
  bool have_ref_ = false;
  double ref_reading_m_ = 0.0;
  double ref_s_m_ = 0.0;
  double max_err_m_ = 0.0;
  int n_readings_ = 0;
};

// gnss.md section 5.4. Box world with GNSS (5 Hz) and the track-yaw aligner, wheel at 2 Hz. A fix
// gets a reading only when a wheel sample arrived since the previous fix, so the readings go to
// the fixes 0 or 0.1 s after a sample: at the last sample the reading lags the fix by up to
// 0.05 m at 0.5 m/s, varying from chunk to chunk. `sigma_m`: GNSS white noise, also the
// fix-variance floor; `drift`: the default drift rate, else none. Known answer: with the flag the
// reading at each fix is the distance driven (constant speed, against the first reading),
// without it the error reaches 0.5 m/s x 0.1 s; never more mismatching chunks with the flag.
void odometer_at_fix_time_case(double sigma_m, bool drift, const fs::path& dir) {
  BoxWorldParams p;
  p.wheel_rate_hz = 2.0;
  p.gnss_sigma_m = sigma_m;
  p.motion_s = 25.0;
  ASSERT_TRUE(test::write_box_dataset(dir / "data", p).is_ok());
  const common::Pose T_true = test::box_T_e_w(p);
  char floor_keys[160];
  std::snprintf(floor_keys,
                sizeof(floor_keys),
                "      align_yaw_min_var_m2: %.17g\n%s",
                sigma_m * sigma_m,
                drift ? "" : "      align_yaw_drift_var_m2_per_s: 1.0e-9\n");
  std::uint64_t mismatch[2] = {0, 0};
  for (const bool on : {false, true}) {
    std::string keys = std::string("      align_yaw_from_track: true\n") + floor_keys;
    if (on) {
      keys += "      align_yaw_wheel_at_fix_time: true\n";
    }
    FixObserver obs(p);
    detail::CoreTestHooks hooks;
    hooks.observer = &obs;
    WheelRun r;
    {
      const HooksScope scope(&hooks);
      r = run_case(p, true, dir / "data", dir / (on ? "on" : "off"), "", keys);
    }
    mismatch[on ? 1 : 0] = r.stats.n_gnss_wheel_mismatch;
    const common::Mat3 dR = T_true.R.transpose() * obs.T_e_w_.R;
    const double err_deg = std::abs(std::atan2(dR(1, 0), dR(0, 0))) * kRadToDeg;
    std::printf(
        "[ odometer at fix time ] gnss %.2f m drift %d flag %-3s: %llu wheel mismatches, %d "
        "alignments, first yaw sigma %.2f deg (error %.2f deg), ATE %.4f m, max reading error "
        "%.3f m over %d fixes\n",
        sigma_m,
        drift ? 1 : 0,
        on ? "on" : "off",
        static_cast<unsigned long long>(r.stats.n_gnss_wheel_mismatch),
        obs.n_alignments_,
        obs.sigma_rad_ * kRadToDeg,
        err_deg,
        r.e.ate_m,
        obs.max_err_m_,
        obs.n_readings_);
    ASSERT_GT(obs.n_readings_, 20);
    if (on) {
      EXPECT_LT(obs.max_err_m_, 1e-6);
    } else {
      EXPECT_NEAR(obs.max_err_m_, 0.05, 1e-6);
    }
  }
  EXPECT_LE(mismatch[1], mismatch[0]);
}

TEST(WheelRobust, OdometerAtFixTimeDefaultNoise) {
  if (!kWithGtsam) {
    GTEST_SKIP() << "the front end follows the backend; measured with GTSAM";
  }
  odometer_at_fix_time_case(0.5, true, test_dir());
}

TEST(WheelRobust, OdometerAtFixTimeLowNoise) {
  if (!kWithGtsam) {
    GTEST_SKIP() << "the front end follows the backend; measured with GTSAM";
  }
  odometer_at_fix_time_case(0.02, false, test_dir());
}

struct AutoDisableRun {
  WheelRun r;
  int n_alignments = 0;
};

AutoDisableRun auto_disable_run(const BoxWorldParams& p,
                                const fs::path& data,
                                const fs::path& dir,
                                int chunks) {
  const std::string wheel_keys =
      "      auto_disable_mismatch_chunks: " + std::to_string(chunks) + "\n";
  FixObserver obs(p);
  detail::CoreTestHooks hooks;
  hooks.observer = &obs;
  AutoDisableRun out;
  {
    const HooksScope scope(&hooks);
    out.r = run_case(p, true, data, dir, wheel_keys, "      align_yaw_from_track: true\n");
  }
  out.n_alignments = obs.n_alignments_;
  return out;
}

// ADR-036. Box world with GNSS (0.5 m, 5 Hz), the track-yaw aligner and 40 s of cruise; the
// odometer reads 2x (v and omega). The wheel factors pull the graph along the circle and every
// chunk disagrees with the GNSS track, so the aligner never aligns and no GNSS factor enters.
// With auto_disable_mismatch_chunks = 3 the wheel is switched off after three such chunks: no
// more wheel factors, the aligner restarts without wheel data and aligns. Known answer: with the
// right scale the switch never fires and the run is the same as with the flag off.
TEST(WheelRobust, AutoDisableWrongOdometerScale) {
  if (!kWithGtsam) {
    GTEST_SKIP() << "needs the GTSAM backend (wheel and GNSS factors in the graph)";
  }
  const fs::path dir = test_dir();
  BoxWorldParams good;
  good.motion_s = 40.0;
  BoxWorldParams bad = good;
  bad.wheel_scale = 2.0;
  ASSERT_TRUE(test::write_box_dataset(dir / "good", good).is_ok());
  ASSERT_TRUE(test::write_box_dataset(dir / "bad", bad).is_ok());
  const AutoDisableRun good_off = auto_disable_run(good, dir / "good", dir / "good_off", 0);
  const AutoDisableRun good_on = auto_disable_run(good, dir / "good", dir / "good_on", 3);
  const AutoDisableRun bad_off = auto_disable_run(bad, dir / "bad", dir / "bad_off", 0);
  const AutoDisableRun bad_on = auto_disable_run(bad, dir / "bad", dir / "bad_on", 3);
  const auto line = [](const char* name, const AutoDisableRun& a) {
    std::printf(
        "[ wheel 2x ] %-9s ATE %.4f m, max yaw %.3f deg, %llu wheel mismatches, disabled %llu, "
        "%llu odom factors (%llu dropped), %d alignments, %llu gnss factors\n",
        name,
        a.r.e.ate_m,
        a.r.e.max_yaw_deg,
        static_cast<unsigned long long>(a.r.stats.n_gnss_wheel_mismatch),
        static_cast<unsigned long long>(a.r.stats.n_wheel_auto_disabled),
        static_cast<unsigned long long>(a.r.stats.n_odom_factors),
        static_cast<unsigned long long>(a.r.stats.n_odom_dropped_disabled),
        a.n_alignments,
        static_cast<unsigned long long>(a.r.stats.n_gnss_factors));
  };
  line("good off", good_off);
  line("good on", good_on);
  line("2x off", bad_off);
  line("2x on", bad_on);
  EXPECT_EQ(good_on.r.stats.n_wheel_auto_disabled, 0U);
  EXPECT_EQ(good_on.r.e.ate_m, good_off.r.e.ate_m);
  EXPECT_EQ(bad_off.r.stats.n_wheel_auto_disabled, 0U);
  EXPECT_EQ(bad_on.r.stats.n_wheel_auto_disabled, 1U);
  EXPECT_GT(bad_on.r.stats.n_odom_dropped_disabled, 0U);
  EXPECT_GE(bad_on.n_alignments, 1);
  EXPECT_GT(bad_on.r.stats.n_gnss_factors, bad_off.r.stats.n_gnss_factors);
  EXPECT_LT(bad_on.r.e.ate_m, bad_off.r.e.ate_m);
}

}  // namespace
}  // namespace mss::pipeline::ct
