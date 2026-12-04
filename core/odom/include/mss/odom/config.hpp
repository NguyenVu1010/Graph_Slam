#pragma once

namespace mss::odom {

// YAML: wheel_odom.*  Loaded and validated by mss::pipeline::load_config.
struct WheelOdomConfig {
  bool enabled = false;               // feature flag
  double wheel_radius_m = 0.0;        // m
  double track_m = 0.0;               // m, wheel separation
  double speed_sigma_mps = 0.0;       // m/s, wheel speed sigma
  double yaw_rate_sigma_radps = 0.0;  // rad/s, per-sample yaw-rate sigma (>= 0)
  // ADR-035: chi-square gate of each wheel delta against the LiDAR relative motion of the same
  // keyframe pair (planar x, y, yaw of o; 3 DoF); a delta above gate_chi2 is not added.
  bool gate_enabled = false;  // feature flag (off: every in-time delta is added)
  double gate_chi2 = 16.266;  // chi-square threshold, 3 DoF (> 0); 16.266 = 0.999
};

}  // namespace mss::odom
