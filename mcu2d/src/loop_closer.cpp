#include "mss2d/loop_closer.hpp"

#include <cmath>

#include "mss2d/degeneracy.hpp"

namespace mss2d {

namespace {

constexpr int kMinQueryPoints = 16;
constexpr int kSmoothRadius = 2;  ///< cells
constexpr float kVMax = 255.0F;
constexpr int kSmoothUnitsPerOccupied = (2 * kSmoothRadius + 1) * (2 * kSmoothRadius + 1);

/// floor() into int, saturated so the conversion is defined for any input.
std::int32_t floor_cell(float u) {
  constexpr float kLimit = 1e6F;
  if (!(u > -kLimit)) {
    return -static_cast<std::int32_t>(kLimit);
  }
  if (u > kLimit) {
    return static_cast<std::int32_t>(kLimit);
  }
  return static_cast<std::int32_t>(std::floor(u));
}

}  // namespace

void compact_submap(const OccupancyGrid& grid, CompactSubmap& out) {
  const int d = kLoopGridDownsample;
  const int side = grid.side() / d;
  out.bits.fill(0U);
  for (int y = 0; y < grid.side(); ++y) {
    for (int x = 0; x < grid.side(); ++x) {
      if (grid.occupied(x, y)) {
        const int k = (y / d) * side + x / d;
        out.bits[static_cast<std::size_t>(k >> 3)] |= static_cast<std::uint8_t>(1U << (k & 7));
      }
    }
  }
}

LoopMatcher::LoopMatcher(const Config& cfg)
    : cfg_(cfg.loop),
      side_(cfg.grid.side_cells / kLoopGridDownsample),
      res_(cfg.grid.resolution_m * static_cast<float>(kLoopGridDownsample)),
      inv_res_(1.0F / res_) {
  for (int d2 = 0; d2 <= 8; ++d2) {
    // Gaussian of the distance, sigma one cell.
    lut_[d2] = static_cast<int>(std::lround(kVMax * std::exp(-0.5F * static_cast<float>(d2))));
  }
}

void LoopMatcher::smooth_row(int y) {
  // Spread the occupied cells of bitmap row y into V (max of the gaussian LUT).
  for (int x = 0; x < side_; ++x) {
    if (!map_->occupied(x, y, side_)) {
      continue;
    }
    for (int dy = -kSmoothRadius; dy <= kSmoothRadius; ++dy) {
      for (int dx = -kSmoothRadius; dx <= kSmoothRadius; ++dx) {
        const int nx = x + dx;
        const int ny = y + dy;
        const int d2 = dx * dx + dy * dy;
        if (nx < 0 || ny < 0 || nx >= side_ || ny >= side_ || d2 > 8) {
          continue;
        }
        std::uint8_t& v = v_[static_cast<std::size_t>(ny * side_ + nx)];
        if (lut_[d2] > v) {
          v = static_cast<std::uint8_t>(lut_[d2]);
        }
      }
    }
  }
}

void LoopMatcher::pool_row(int b) {
  // pool(a, b) = max V over [a, a + kBlock) x [b, b + kBlock), a, b in [1 - kBlock, side).
  const int ps = side_ + kBlock - 1;
  for (int a = 0; a < ps; ++a) {
    int m = 0;
    for (int j = 0; j < kBlock; ++j) {
      for (int i = 0; i < kBlock; ++i) {
        const int v = v_at(a - (kBlock - 1) + i, b - (kBlock - 1) + j);
        m = v > m ? v : m;
      }
    }
    pool_[static_cast<std::size_t>(b * ps + a)] = static_cast<std::uint8_t>(m);
  }
}

int LoopMatcher::pool_at(int ix, int iy) const {
  const int a = ix + kBlock - 1;
  const int b = iy + kBlock - 1;
  const int ps = side_ + kBlock - 1;
  return a >= 0 && b >= 0 && a < ps && b < ps ? pool_[static_cast<std::size_t>(b * ps + a)] : 0;
}

bool LoopMatcher::sample(const Vec2f& p_s, float& v, float& dv_dx, float& dv_dy) const {
  const float u = p_s.x * inv_res_ + 0.5F * static_cast<float>(side_) - 0.5F;
  const float w = p_s.y * inv_res_ + 0.5F * static_cast<float>(side_) - 0.5F;
  const float hi = static_cast<float>(side_ - 1);
  if (!(u >= 0.0F && w >= 0.0F && u < hi && w < hi)) {
    return false;
  }
  const int i = static_cast<int>(u);
  const int j = static_cast<int>(w);
  const float fx = u - static_cast<float>(i);
  const float fy = w - static_cast<float>(j);
  const float v00 = static_cast<float>(v_at(i, j));
  const float v10 = static_cast<float>(v_at(i + 1, j));
  const float v01 = static_cast<float>(v_at(i, j + 1));
  const float v11 = static_cast<float>(v_at(i + 1, j + 1));
  const float d_fx = (1.0F - fy) * (v10 - v00) + fy * (v11 - v01);
  const float d_fy = (1.0F - fx) * (v01 - v00) + fx * (v11 - v10);
  v = ((1.0F - fx) * (1.0F - fy) * v00 + fx * (1.0F - fy) * v10 + (1.0F - fx) * fy * v01 +
       fx * fy * v11) /
      kVMax;
  dv_dx = d_fx * inv_res_ / kVMax;
  dv_dy = d_fy * inv_res_ / kVMax;
  return true;
}

float LoopMatcher::score_at(const Pose2& T) const {
  float sum = 0.0F;
  for (int m = 0; m < n_q_; ++m) {
    float v = 0.0F;
    float gx = 0.0F;
    float gy = 0.0F;
    if (sample(T * q_[static_cast<std::size_t>(m)], v, gx, gy)) {
      sum += v;
    }
  }
  return sum / static_cast<float>(n_q_);
}

LoopMatch LoopMatcher::match(const CompactSubmap& map,
                             const PointCloud2d& pts_l,
                             const Pose2& guess,
                             float window_m,
                             float window_rad) {
  begin(map, pts_l.pts.data(), static_cast<int>(pts_l.count), guess, window_m, window_rad);
  WorkMeter unlimited;
  while (!run(unlimited)) {
  }
  return out_;
}

void LoopMatcher::begin(const CompactSubmap& map,
                        const Vec2f* pts_l,
                        int n,
                        const Pose2& guess,
                        float window_m,
                        float window_rad) {
  map_ = &map;
  guess_ = guess;
  window_m_ = window_m;
  window_rad_ = window_rad;
  out_ = LoopMatch{};
  out_.T_s_l = guess;
  // Query: an even stride through the scan, at most max_query_points.
  const int stride = (n + cfg_.max_query_points - 1) / cfg_.max_query_points;
  n_q_ = 0;
  for (int k = 0; stride > 0 && k < n; k += stride) {
    q_[static_cast<std::size_t>(n_q_++)] = pts_l[k];
  }
  out_.n_points = n_q_;
  if (n_q_ < kMinQueryPoints) {
    out_.status = LoopStatus::kTooFewPoints;
    phase_ = Phase::kDone;
    return;
  }
  // Lattice guess + (i res, j res, k step); the best sum starts at the acceptance threshold.
  w_cells_ = static_cast<int>(std::floor(window_m * inv_res_ + 1e-3F));
  n_ang_ = static_cast<int>(std::floor(window_rad / cfg_.angle_step_rad + 1e-3F));
  best_ = static_cast<int>(std::ceil(cfg_.min_score * kVMax * static_cast<float>(n_q_))) - 1;
  found_ = false;
  best_d2_ = 0;
  best_i_ = 0;
  best_j_ = 0;
  best_k_ = 0;
  k_ = -n_ang_;
  row_ = 0;
  phase_ = Phase::kClear;
}

void LoopMatcher::next_block() {
  bi_ += kBlock;
  if (bi_ > w_cells_) {
    bi_ = -w_cells_;
    bj_ += kBlock;
  }
}

bool LoopMatcher::run(WorkMeter& meter) {
  const int ps = side_ + kBlock - 1;
  while (phase_ != Phase::kDone && !meter.exhausted()) {
    switch (phase_) {
      case Phase::kDone:
        break;
      case Phase::kClear:
        v_.fill(0U);
        meter.spend(side_ * side_ / 16 + n_q_);  // with the query copy of begin()
        phase_ = Phase::kSmooth;
        break;
      case Phase::kSmooth: {
        int occupied = 0;
        for (int x = 0; x < side_; ++x) {
          occupied += map_->occupied(x, row_, side_) ? 1 : 0;
        }
        smooth_row(row_);
        meter.spend(side_ + kSmoothUnitsPerOccupied * occupied);
        if (++row_ >= side_) {
          row_ = 0;
          phase_ = Phase::kPool;
        }
        break;
      }
      case Phase::kPool:
        pool_row(row_);
        meter.spend(kBlock * kBlock * ps);
        if (++row_ >= ps) {
          phase_ = Phase::kYaw;
        }
        break;
      case Phase::kYaw: {
        // Rotate the query once per yaw; the translations are integer cell offsets.
        const float half = 0.5F * static_cast<float>(side_);
        const float yaw = guess_.yaw + static_cast<float>(k_) * cfg_.angle_step_rad;
        const float c = std::cos(yaw);
        const float s = std::sin(yaw);
        for (int m = 0; m < n_q_; ++m) {
          const Vec2f& p = q_[static_cast<std::size_t>(m)];
          cu_[static_cast<std::size_t>(m)] =
              floor_cell((guess_.x + c * p.x - s * p.y) * inv_res_ + half);
          cv_[static_cast<std::size_t>(m)] =
              floor_cell((guess_.y + s * p.x + c * p.y) * inv_res_ + half);
        }
        meter.spend(n_q_);
        bi_ = -w_cells_;
        bj_ = -w_cells_;
        phase_ = Phase::kBlock;
        break;
      }
      case Phase::kBlock: {
        if (bj_ > w_cells_) {
          end_of_yaw();
          break;
        }
        int bound = 0;
        for (int m = 0; m < n_q_; ++m) {
          bound += pool_at(cu_[static_cast<std::size_t>(m)] + bi_,
                           cv_[static_cast<std::size_t>(m)] + bj_);
        }
        meter.spend(n_q_);
        if (bound < best_) {
          next_block();  // no shift of this block can reach the best (or the threshold)
        } else {
          i_ = bi_;
          j_ = bj_;
          phase_ = Phase::kShift;
        }
        break;
      }
      case Phase::kShift: {
        int sum = 0;
        for (int m = 0; m < n_q_; ++m) {
          sum += v_at(cu_[static_cast<std::size_t>(m)] + i_, cv_[static_cast<std::size_t>(m)] + j_);
        }
        meter.spend(n_q_);
        const int d2 = i_ * i_ + j_ * j_ + k_ * k_;
        if (sum > best_ || (found_ && sum == best_ && d2 < best_d2_)) {
          best_ = sum;
          found_ = true;
          best_d2_ = d2;
          best_i_ = i_;
          best_j_ = j_;
          best_k_ = k_;
        }
        if (++i_ >= bi_ + kBlock || i_ > w_cells_) {
          i_ = bi_;
          if (++j_ >= bj_ + kBlock || j_ > w_cells_) {
            next_block();
            phase_ = Phase::kBlock;
          }
        }
        break;
      }
      case Phase::kRefine:
        refine_iteration();
        meter.spend(n_q_);
        if (++it_ >= cfg_.refine_iterations) {
          phase_ = Phase::kFinish;
        }
        break;
      case Phase::kFinish:
        finish();
        meter.spend(3 * n_q_);
        phase_ = Phase::kDone;
        break;
    }
  }
  return phase_ == Phase::kDone;
}

void LoopMatcher::end_of_yaw() {
  if (++k_ <= n_ang_) {
    phase_ = Phase::kYaw;
    return;
  }
  if (!found_) {
    out_.status = LoopStatus::kLowScore;
    phase_ = Phase::kDone;
    return;
  }
  out_.coarse_score = static_cast<float>(best_) / (kVMax * static_cast<float>(n_q_));
  T_ = Pose2(guess_.x + static_cast<float>(best_i_) * res_,
             guess_.y + static_cast<float>(best_j_) * res_,
             guess_.yaw + static_cast<float>(best_k_) * cfg_.angle_step_rad);
  prev_T_ = T_;
  prev_cost_ = 0.0F;
  delta_ = Vec3f{};
  h_last_ = Mat3f{};
  it_ = 0;
  phase_ = Phase::kRefine;
}

void LoopMatcher::refine_iteration() {
  // Gauss-Newton on r = 1 - V(T p), right perturbation; J_r_delta = -grad V^T [R, R perp(p)]
  // (same form as residual_jacobian). A rising cost halves the step from the last pose.
  Mat3f h;
  float g[3] = {0.0F, 0.0F, 0.0F};
  float cost = 0.0F;
  const float c = std::cos(T_.yaw);
  const float s = std::sin(T_.yaw);
  for (int m = 0; m < n_q_; ++m) {
    const Vec2f& p = q_[static_cast<std::size_t>(m)];
    float v = 0.0F;
    float gx = 0.0F;
    float gy = 0.0F;
    if (!sample(T_ * p, v, gx, gy)) {
      continue;
    }
    const float r = 1.0F - v;
    Vec3f j;
    j[0] = -(gx * c + gy * s);
    j[1] = -(-gx * s + gy * c);
    j[2] = -j[0] * p.y + j[1] * p.x;
    for (int a = 0; a < 3; ++a) {
      for (int b = a; b < 3; ++b) {
        h(a, b) += j[a] * j[b];
      }
      g[a] += j[a] * r;
    }
    cost += r * r;
  }
  if (it_ > 0 && cost > prev_cost_) {
    for (int a = 0; a < 3; ++a) {
      delta_[a] *= 0.5F;
    }
    T_ = prev_T_ * Pose2::exp(delta_);
    return;
  }
  h(1, 0) = h(0, 1);
  h(2, 0) = h(0, 2);
  h(2, 1) = h(1, 2);
  h_last_ = h;
  // Step on the well-conditioned eigen-directions only.
  const SymEigen3 e = sym_eigen3(h);
  delta_ = Vec3f{};
  const float floor = 1e-6F * e.values[2];
  for (int k = 0; k < 3; ++k) {
    if (!(e.values[k] > floor)) {
      continue;
    }
    const float vg = e.vectors(0, k) * g[0] + e.vectors(1, k) * g[1] + e.vectors(2, k) * g[2];
    for (int a = 0; a < 3; ++a) {
      delta_[a] -= vg / e.values[k] * e.vectors(a, k);
    }
  }
  prev_T_ = T_;
  prev_cost_ = cost;
  T_ = T_ * Pose2::exp(delta_);
}

void LoopMatcher::finish() {
  // Keep the last accepted iterate if the final step went uphill.
  if (score_at(T_) < score_at(prev_T_)) {
    T_ = prev_T_;
  }
  out_.T_s_l = T_;
  out_.score = score_at(T_);

  // Translation block: lambda_min / lambda_max of [[a, b], [b, d]].
  const float a = h_last_(0, 0);
  const float b = h_last_(0, 1);
  const float d = h_last_(1, 1);
  const float mean = 0.5F * (a + d);
  const float rad = std::sqrt(0.25F * (a - d) * (a - d) + b * b);
  out_.eig_ratio = mean + rad > 0.0F ? (mean - rad) / (mean + rad) : 0.0F;

  const float dx = T_.x - guess_.x;
  const float dy = T_.y - guess_.y;
  if (out_.score < cfg_.min_score) {
    out_.status = LoopStatus::kLowScore;
  } else if (out_.eig_ratio < cfg_.min_eig_ratio) {
    out_.status = LoopStatus::kDegenerate;
  } else if (std::abs(dx) > window_m_ + res_ || std::abs(dy) > window_m_ + res_ ||
             std::abs(normalize_angle(T_.yaw - guess_.yaw)) > window_rad_ + cfg_.angle_step_rad) {
    out_.status = LoopStatus::kOutsideWindow;
  } else {
    out_.status = LoopStatus::kAccepted;
  }
}

}  // namespace mss2d
