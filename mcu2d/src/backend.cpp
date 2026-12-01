#include "mss2d/backend.hpp"

#include <cmath>

namespace mss2d {

namespace {

Pose2d to_double(const Pose2& p) {
  return Pose2d(p.x, p.y, p.yaw);
}

Pose2 to_float(const Pose2d& p) {
  return Pose2(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.yaw));
}

float clamp_window(float lo, float per_m, double path_m, float hi) {
  const float w = lo + per_m * static_cast<float>(path_m);
  return w < hi ? w : hi;
}

}  // namespace

Backend::Backend(const Config& cfg)
    : cfg_(cfg), graph_(cfg.graph, cfg.loop.cauchy_c), matcher_(cfg) {}

int Backend::node_of_submap(std::uint32_t id) const {
  for (int k = 0; k < graph_.n_nodes(); ++k) {
    if (node_submap_[static_cast<std::size_t>(k)] == id) {
      return k;
    }
  }
  return -1;
}

void Backend::on_scan_done(FrontEnd& fe) {
  intake(fe);
  (void)run_slice(fe, SliceBudget{});
}

// --- intake (scan boundary) ---

void Backend::intake(FrontEnd& fe) {
  if (!fe.has_pose()) {
    return;
  }
  ++stats_.n_scans;
  // Travelled path and travel along flagged directions, from consecutive front-end poses.
  const ScanPose& p = fe.last_pose();
  if (have_prev_) {
    const double d = std::hypot(static_cast<double>(p.T_w_b.x - prev_T_w_b_.x),
                                static_cast<double>(p.T_w_b.y - prev_T_w_b_.y));
    path_m_ += d;
    deg_[0] += d * static_cast<double>(p.degenerate_xy_w.xx);
    deg_[1] += d * static_cast<double>(p.degenerate_xy_w.xy);
    deg_[2] += d * static_cast<double>(p.degenerate_xy_w.yy);
  }
  prev_T_w_b_ = p.T_w_b;
  have_prev_ = true;

  // Submap ids are sequential: the k-th submap started has id k - 1.
  const FrontEndStats& st = fe.stats();
  while (seen_started_ < st.n_submaps_started) {
    Started& s = started_[static_cast<std::size_t>(n_started_ % kSubmapPoolSize)];
    s.id = seen_started_++;
    s.path_m = path_m_;
    for (int a = 0; a < 3; ++a) {
      s.deg[a] = deg_[a];
    }
    ++n_started_;
  }
  // The front end finishes at most one submap per scan.
  if (st.n_submaps_finished <= seen_finished_) {
    return;
  }
  seen_finished_ = st.n_submaps_finished;
  if (next_node_ >= kMaxGraphNodes) {
    ++stats_.n_dropped_nodes;
    return;
  }
  if (n_queued_ >= kBackendQueueSize) {
    ++stats_.n_refused_queue;  // the front end goes on; this submap is not in the graph
    return;
  }
  const int k = fe.n_finished_submaps() - 1;
  const OccupancyGrid& g = fe.finished_submap(k);
  Pending& e = queue_[static_cast<std::size_t>((q_head_ + n_queued_) % kBackendQueueSize)];
  e.id = fe.finished_submap_id(k);
  e.node = next_node_++;
  e.scan = stats_.n_scans;
  e.origin = g.T_w_s();
  // Query: the last scan, which the just finished submap contains.
  e.T_s_l = e.origin.inverse() * (p.T_w_b * fe.T_b_l());
  e.path_m = path_m_;
  // Path and degenerate travel when this submap started (current values if not recorded).
  e.path_start_m = path_m_;
  for (int a = 0; a < 3; ++a) {
    e.deg_start[a] = deg_[a];
  }
  for (int s = 0; s < kSubmapPoolSize && s < n_started_; ++s) {
    const Started& r = started_[static_cast<std::size_t>(s)];
    if (r.id == e.id) {
      e.path_start_m = r.path_m;
      for (int a = 0; a < 3; ++a) {
        e.deg_start[a] = r.deg[a];
      }
    }
  }
  // The same even stride as LoopMatcher::begin(), which then takes every point.
  const PointCloud2d& pts = fe.last_points();
  const int n = static_cast<int>(pts.count);
  const int stride = (n + cfg_.loop.max_query_points - 1) / cfg_.loop.max_query_points;
  e.n_q = 0;
  for (int i = 0; stride > 0 && i < n; i += stride) {
    e.q[static_cast<std::size_t>(e.n_q++)] = pts.pts[static_cast<std::size_t>(i)];
  }
  // The front end may recycle the grid: keep the bitmap now.
  compact_submap(g, maps_[static_cast<std::size_t>(e.node)]);
  ++n_queued_;
  if (static_cast<std::uint32_t>(n_queued_) > stats_.max_queue_depth) {
    stats_.max_queue_depth = static_cast<std::uint32_t>(n_queued_);
  }
}

// --- slices ---

std::int64_t Backend::run_slice(FrontEnd& fe, const SliceBudget& budget) {
  WorkMeter meter(budget);
  while (!(state_ == State::kIdle && n_queued_ == 0) && !meter.exhausted()) {
    run_state(fe, meter);
  }
  const std::int64_t used = meter.used();
  if (used > 0) {
    ++stats_.n_slices;
    stats_.work_units += used;
    stats_.max_slice_units = used > stats_.max_slice_units ? used : stats_.max_slice_units;
  }
  return used;
}

void Backend::run_state(FrontEnd& fe, WorkMeter& meter) {
  switch (state_) {
    case State::kIdle:
      meter.spend(1);
      state_ = State::kAddNode;
      break;
    case State::kAddNode:
      add_node(head());
      meter.spend(kNodeUnits);
      if (!cfg_.loop.enabled || j_ == 0) {
        pop();
      } else {
        state_ = State::kSelect;
      }
      break;
    case State::kSelect:
      select_candidates(head());
      meter.spend(kStepUnits + kSelectUnitsPerNode * j_);
      if (n_cand_ == 0) {
        pop();
      } else {
        state_ = State::kVerify;
      }
      break;
    case State::kVerify:
      verify_next(meter);
      break;
    case State::kMatch:
      if (matcher_.run(meter)) {
        on_match_done();
        state_ = State::kVerify;
      }
      break;
    case State::kSolve:
    case State::kResolve:
      if (graph_.advance(meter) != SolveStatus::kRunning) {
        after_solve(meter);
      }
      break;
    case State::kCorrect:
      correct(fe);
      meter.spend(kStepUnits);
      pop();
      break;
  }
}

void Backend::pop() {
  q_head_ = (q_head_ + 1) % kBackendQueueSize;
  --n_queued_;
  state_ = State::kIdle;
}

Info3 Backend::odometry_info(
    int i, double path_m, const double deg[3], float dyaw, float yaw_j) const {
  const GraphConfig& g = cfg_.graph;
  const double d = path_m - node_path_[static_cast<std::size_t>(i)];
  const double sxy = static_cast<double>(g.odom_sigma_xy_m) + g.odom_sigma_xy_per_m * d;
  const double syaw = static_cast<double>(g.odom_sigma_yaw_rad) + g.odom_sigma_yaw_per_m * d +
                      g.odom_sigma_yaw_per_rad * std::abs(static_cast<double>(dyaw));
  // Sigma_xy = sxy^2 I + k^2 tr(D) D, D = sum over the scans of step * u u^T (m): for travel
  // L along one flagged direction u, k L along u, the wheel scale error (docs/backend.md).
  double dm[3];
  for (int a = 0; a < 3; ++a) {
    dm[a] = deg[a] - node_deg_[static_cast<std::size_t>(i)][static_cast<std::size_t>(a)];
  }
  const double k2 = static_cast<double>(g.odom_degenerate_fraction) * g.odom_degenerate_fraction;
  const double tr = dm[0] + dm[2];
  const double wxx = sxy * sxy + k2 * tr * dm[0];
  const double wxy = k2 * tr * dm[1];
  const double wyy = sxy * sxy + k2 * tr * dm[2];
  // Into frame j (the residual's frame): R^T W R.
  const double c = std::cos(static_cast<double>(yaw_j));
  const double s = std::sin(static_cast<double>(yaw_j));
  const double axx = c * c * wxx + 2.0 * c * s * wxy + s * s * wyy;
  const double axy = -c * s * wxx + (c * c - s * s) * wxy + c * s * wyy;
  const double ayy = s * s * wxx - 2.0 * c * s * wxy + c * c * wyy;
  const double det = axx * ayy - axy * axy;
  Info3 info;
  info.v[0] = static_cast<float>(ayy / det);
  info.v[1] = static_cast<float>(-axy / det);
  info.v[3] = static_cast<float>(axx / det);
  info.v[5] = static_cast<float>(1.0 / (syaw * syaw));
  return info;
}

void Backend::add_node(const Pending& p) {
  int j = 0;
  if (graph_.n_nodes() == 0) {
    j = graph_.add_node(to_double(p.origin));
  } else {
    // The graph and front-end frames coincide at the newest node (corrections keep it so).
    const int i = graph_.n_nodes() - 1;
    const Pose2 Z = last_origin_fe_.inverse() * p.origin;
    j = graph_.add_node(graph_.node(i) * to_double(Z));
    const Info3 info = odometry_info(i, p.path_start_m, p.deg_start, Z.yaw, p.origin.yaw);
    (void)graph_.add_edge(i, j, Z, info, EdgeKind::kOdometry);  // room is kept for it
  }
  j_ = j;  // == p.node: intake reserved it
  node_submap_[static_cast<std::size_t>(j)] = p.id;
  node_path_[static_cast<std::size_t>(j)] = p.path_start_m;
  for (int a = 0; a < 3; ++a) {
    node_deg_[static_cast<std::size_t>(j)][static_cast<std::size_t>(a)] = p.deg_start[a];
  }
  last_origin_fe_ = p.origin;
  ++stats_.n_nodes;
}

void Backend::select_candidates(const Pending& p) {
  const LoopConfig& lc = cfg_.loop;
  q_w_ = graph_.node(j_) * to_double(p.T_s_l);
  // Nearest candidates inside the drift-grown radius, at least min_path_m back.
  n_cand_ = 0;
  std::array<double, kMaxLoopCandidates> cand_d{};
  for (int i = 0; i < j_; ++i) {
    const double path = p.path_m - node_path_[static_cast<std::size_t>(i)];
    if (path < static_cast<double>(lc.min_path_m)) {
      continue;
    }
    const Pose2d& X = graph_.node(i);
    const double dist = std::hypot(q_w_.x - X.x, q_w_.y - X.y);
    if (dist > static_cast<double>(lc.search_radius_m) + lc.drift_per_m * path) {
      continue;
    }
    int k = 0;
    if (n_cand_ < lc.max_candidates) {
      k = n_cand_++;
    } else if (dist < cand_d[static_cast<std::size_t>(n_cand_ - 1)]) {
      k = n_cand_ - 1;  // replaces the farthest
    } else {
      continue;
    }
    while (k > 0 && cand_d[static_cast<std::size_t>(k - 1)] > dist) {
      cand_[static_cast<std::size_t>(k)] = cand_[static_cast<std::size_t>(k - 1)];
      cand_d[static_cast<std::size_t>(k)] = cand_d[static_cast<std::size_t>(k - 1)];
      --k;
    }
    cand_[static_cast<std::size_t>(k)] = i;
    cand_d[static_cast<std::size_t>(k)] = dist;
  }
  c_ = 0;
  n_added_ = 0;
}

void Backend::verify_next(WorkMeter& meter) {
  meter.spend(kStepUnits);
  if (c_ >= n_cand_) {
    if (n_added_ == 0) {
      pop();
      return;
    }
    const SolveStatus s = graph_.begin_solve();
    ++stats_.n_solves;
    meter.spend(PoseGraph::kOrderUnitsPerItem * (graph_.n_nodes() + graph_.n_edges()));
    if (s == SolveStatus::kTooLarge) {
      for (int k = 0; k < n_added_; ++k) {
        graph_.set_edge_active(added_[static_cast<std::size_t>(k)], false);
      }
      stats_.n_rejected_capacity += static_cast<std::uint32_t>(n_added_);
      last_solve_ = graph_.report();
      pop();
      return;
    }
    state_ = State::kSolve;
    return;
  }
  const LoopConfig& lc = cfg_.loop;
  const int i = cand_[static_cast<std::size_t>(c_)];
  // Keep room for the odometry edges of the nodes still to come.
  if (graph_.n_edges() >= kMaxGraphEdges - (kMaxGraphNodes - graph_.n_nodes())) {
    ++stats_.n_rejected_capacity;
    ++c_;
    return;
  }
  const Pending& p = head();
  const double path = p.path_m - node_path_[static_cast<std::size_t>(i)];
  const float wm = clamp_window(lc.min_window_m, lc.drift_per_m, path, lc.max_window_m);
  const float wr = clamp_window(lc.min_window_rad, lc.drift_rad_per_m, path, lc.max_window_rad);
  const Pose2 guess = to_float(graph_.node(i).inverse() * q_w_);
  ++stats_.n_candidates;
  matcher_.begin(maps_[static_cast<std::size_t>(i)], p.q.data(), p.n_q, guess, wm, wr);
  state_ = State::kMatch;
}

void Backend::on_match_done() {
  const LoopMatch& m = matcher_.result();
  const int i = cand_[static_cast<std::size_t>(c_++)];
  switch (m.status) {
    case LoopStatus::kAccepted:
      break;
    case LoopStatus::kDegenerate:
      ++stats_.n_rejected_degenerate;
      return;
    case LoopStatus::kOutsideWindow:
      ++stats_.n_rejected_window;
      return;
    case LoopStatus::kLowScore:
    case LoopStatus::kTooFewPoints:
      ++stats_.n_rejected_score;
      return;
  }
  const LoopConfig& lc = cfg_.loop;
  const Pose2 Z = m.T_s_l * head().T_s_l.inverse();  // T_si_sj
  const int e =
      graph_.add_edge(i, j_, Z, Info3::diagonal(lc.sigma_xy_m, lc.sigma_yaw_rad), EdgeKind::kLoop);
  if (e >= 0) {
    added_[static_cast<std::size_t>(n_added_++)] = e;
  }
}

void Backend::after_solve(WorkMeter& meter) {
  meter.spend(kStepUnits + PoseGraph::kCostUnitsPerEdge * n_added_);
  if (state_ == State::kSolve) {
    // Consistency with the rest of the graph: a new loop the kernel left with a large chi2
    // disagrees with the odometry and the older loops; drop it and solve again.
    bool dropped = false;
    for (int k = 0; k < n_added_; ++k) {
      const int e = added_[static_cast<std::size_t>(k)];
      if (graph_.chi2(e) > static_cast<double>(cfg_.loop.max_chi2)) {
        graph_.set_edge_active(e, false);
        ++stats_.n_rejected_chi2;
        dropped = true;
      } else {
        ++stats_.n_loops;
      }
    }
    if (dropped) {
      (void)graph_.begin_solve();
      ++stats_.n_solves;
      meter.spend(PoseGraph::kOrderUnitsPerItem * (graph_.n_nodes() + graph_.n_edges()));
      state_ = State::kResolve;
      return;
    }
  }
  last_solve_ = graph_.report();
  state_ = State::kCorrect;
}

void Backend::correct(FrontEnd& fe) {
  // The correction of the node just optimised, from its origin in the front-end frame; the
  // front-end frame changes only here, so the origin and the queued ones are still in it,
  // however many scans ran since their intake.
  const Pose2 C = to_float(graph_.node(j_)) * last_origin_fe_.inverse();
  fe.apply_correction(C);
  last_origin_fe_ = C * last_origin_fe_;
  prev_T_w_b_ = C * prev_T_w_b_;
  for (int k = 1; k < n_queued_; ++k) {
    Pending& p = queue_[static_cast<std::size_t>((q_head_ + k) % kBackendQueueSize)];
    p.origin = C * p.origin;
  }
  const std::uint32_t latency = stats_.n_scans - head().scan;
  ++stats_.n_corrections;
  stats_.sum_correction_latency_scans += latency;
  stats_.max_correction_latency_scans =
      latency > stats_.max_correction_latency_scans ? latency : stats_.max_correction_latency_scans;
}

}  // namespace mss2d
