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
  // ADR-036: after this many consecutive chunks at which the track-yaw aligner finds the GNSS
  // track and the wheel travel in disagreement, the wheel is switched off for the rest of the
  // run (no more wheel factors, no wheel readings to the aligner), chunks (>= 0; 0: never).
  // Acts only with gnss.enabled and gnss.align_yaw_from_track.
  int auto_disable_mismatch_chunks = 0;
};

}  // namespace mss::odom
