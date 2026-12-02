// Time-sliced backend (docs/backend.md section 7): the work meter, and a model of the MCU
// superloop on the revisit scenario, where per scan period the front end runs, then the
// backend takes the scan in and gets one slice of K work units.
#include <cmath>
#include <cstdio>
#include <memory>

#include <gtest/gtest.h>

#include "frontend_sim.hpp"
#include "mss2d/backend.hpp"
#include "mss2d/work_meter.hpp"
#include "sim_world.hpp"

namespace mss2d {
namespace {

constexpr int kRpeDeltaScans = 10;
/// Largest atomic chunk at the defaults (a smoothing row, every cell occupied): a slice
/// spends at most its budget plus this.
constexpr std::int64_t kMaxChunkUnits = 2600;

/// Advances by `step_ns` at every reading.
class SteppingClock final : public SliceClock {
 public:
  explicit SteppingClock(std::int64_t step_ns) : step_ns_(step_ns) {}
  std::int64_t now_ns() const override {
    t_ += step_ns_;
    ++reads_;
    return t_;
  }
  int reads() const { return reads_; }

 private:
  std::int64_t step_ns_;
  mutable std::int64_t t_ = 0;
  mutable int reads_ = 0;
};

TEST(WorkMeter, FirstChunkAlwaysRunsThenTheUnitBudgetStops) {
  WorkMeter m(SliceBudget::units(10));
  EXPECT_FALSE(m.exhausted());
  m.spend(25);  // one chunk larger than the budget
  EXPECT_TRUE(m.exhausted());
  WorkMeter unlimited;
  unlimited.spend(1000000000);
  EXPECT_FALSE(unlimited.exhausted());
}

TEST(WorkMeter, TheClockIsPolledEveryFewChunksAndEndsTheSlice) {
  SteppingClock clock(1000);  // 1 us per reading
  SliceBudget b;
  b.clock = &clock;
  b.max_ns = 5500;  // deadline after the fifth poll
  WorkMeter m(b);
  int chunks = 0;
  while (!m.exhausted()) {
    m.spend(100);
    ++chunks;
  }
  // One reading at the start, then one every kClockPollUnits (1 024) units.
  EXPECT_EQ(clock.reads(), 1 + 6);
  EXPECT_EQ(m.used(), 100 * chunks);
  EXPECT_GE(m.used(), 6 * WorkMeter::kClockPollUnits);
  EXPECT_LT(m.used(), 7 * WorkMeter::kClockPollUnits);
}

Config config_for(const sim::Scenario& sc) {
  Config cfg;
  cfg.scan_rate_hz = static_cast<float>(sc.lidar.rate_hz);
  cfg.lidar.x_m = static_cast<float>(sc.lidar.T_b_l.x);
  cfg.lidar.y_m = static_cast<float>(sc.lidar.T_b_l.y);
  cfg.lidar.yaw_rad = static_cast<float>(sc.lidar.T_b_l.yaw);
  return cfg;
}

sim::RunResult run(const sim::Scenario& sc, const Config& cfg, std::int64_t units) {
  sim::BackendRun b;
  b.enabled = true;
  b.units_per_scan = units;
  return sim::run_frontend(sc, cfg, b);
}

void print(const char* name, const sim::RunResult& r, const sim::Metrics& m) {
  const BackendStats& s = r.backend->stats();
  std::int64_t worst = 0;
  for (const std::int64_t u : r.slice_units) {
    worst = u > worst ? u : worst;
  }
  std::printf(
      "[ %-9s ] ATE %.4f m, loops %u of %u candidates, nodes %u, refused %u, queue max %u, "
      "corrections %u latency max %u scans, slices after the run %d, largest slice %lld\n",
      name,
      m.ate_rmse_m,
      s.n_loops,
      s.n_candidates,
      s.n_nodes,
      s.n_refused_queue,
      s.max_queue_depth,
      s.n_corrections,
      s.max_correction_latency_scans,
      r.drain_slices,
      static_cast<long long>(worst));
}

TEST(BackendSuperloop, BudgetsFromUnlimitedToTinyConvergeAndRefuseWhenTheQueueIsFull) {
  const sim::Scenario sc = sim::revisit_scenario();
  const Config cfg = config_for(sc);
  ASSERT_TRUE(cfg.validate().is_ok());
  const sim::RunResult fe_only = sim::run_frontend(sc, cfg);
  const sim::RunResult complete = sim::run_frontend(sc, cfg, true);   // on_scan_done()
  const sim::RunResult unlimited = run(sc, cfg, kUnlimitedWork - 1);  // sliced, never stops
  constexpr std::int64_t kWide = 200000;
  constexpr std::int64_t kTiny = 20000;
  const sim::RunResult wide = run(sc, cfg, kWide);
  const sim::RunResult tiny = run(sc, cfg, kTiny);
  const sim::Metrics m_fe = sim::evaluate(sim::poses_of(fe_only.est), fe_only.truth, 10);
  const sim::Metrics m_complete = sim::evaluate(complete.optimized, complete.truth, 10);
  const sim::Metrics m_wide = sim::evaluate(wide.optimized, wide.truth, kRpeDeltaScans);
  const sim::Metrics m_tiny = sim::evaluate(tiny.optimized, tiny.truth, kRpeDeltaScans);
  print("complete", complete, m_complete);
  print("200k/scan", wide, m_wide);
  print("20k/scan", tiny, m_tiny);

  // Run to completion through slices: bit-identical to on_scan_done().
  ASSERT_EQ(unlimited.optimized.size(), complete.optimized.size());
  for (std::size_t k = 0; k < complete.optimized.size(); ++k) {
    ASSERT_EQ(unlimited.optimized[k].x, complete.optimized[k].x) << k;
    ASSERT_EQ(unlimited.optimized[k].y, complete.optimized[k].y) << k;
    ASSERT_EQ(unlimited.optimized[k].yaw, complete.optimized[k].yaw) << k;
  }
  EXPECT_EQ(unlimited.backend->stats().n_loops, complete.backend->stats().n_loops);
  EXPECT_EQ(unlimited.drain_slices, 0);

  for (const sim::RunResult* r : {&unlimited, &wide, &tiny}) {
    // (a) The front end's time holds no backend work: intake() spends no work units, and
    // until the first correction the front end runs exactly as without a backend.
    EXPECT_EQ(r->units_outside_slices, 0);
    std::size_t same = 0;
    while (same < r->est.size() && r->est[same].T_w_b.x == fe_only.est[same].T_w_b.x &&
           r->est[same].T_w_b.y == fe_only.est[same].T_w_b.y) {
      ++same;
    }
    EXPECT_GT(same, r->est.size() * 3 / 4);  // the loops close at the end of the lap
    EXPECT_EQ(r->backend->stats().n_dropped_nodes, 0U);
    EXPECT_TRUE(r->backend->idle());
  }
  // Each slice spends its budget plus at most one chunk.
  for (const std::int64_t u : wide.slice_units) {
    EXPECT_LE(u, kWide + kMaxChunkUnits);
  }
  for (const std::int64_t u : tiny.slice_units) {
    EXPECT_LE(u, kTiny + kMaxChunkUnits);
  }

  // (b) A budget of about 0.2-0.4 ms of host time per scan converges to the same estimate:
  // same loops, every submap taken in, the corrections a few scans late. Measured: ATE
  // 0.1035 m against 0.1043 m, 16 scans of latency on average, at most 18.
  EXPECT_EQ(wide.backend->stats().n_loops, complete.backend->stats().n_loops);
  EXPECT_EQ(wide.backend->stats().n_candidates, complete.backend->stats().n_candidates);
  EXPECT_EQ(wide.backend->stats().n_refused_queue, 0U);
  EXPECT_NEAR(m_wide.ate_rmse_m, m_complete.ate_rmse_m, 0.01);
  EXPECT_GT(wide.backend->stats().max_correction_latency_scans, 0U);

  // (c) A tenth of that: the candidates of the final corridor queue up behind each other,
  // the loops still close, later (and after the run), and the estimate stays well below the
  // front end's. Measured: 4 loops, latency up to 128 scans, ATE 0.30 m against 0.72 m.
  EXPECT_GE(tiny.backend->stats().n_loops, 3U);
  EXPECT_GT(tiny.backend->stats().max_correction_latency_scans,
            wide.backend->stats().max_correction_latency_scans);
  EXPECT_GT(tiny.drain_slices, 0);
  EXPECT_LT(m_tiny.ate_rmse_m, 0.6 * m_fe.ate_rmse_m);

  // (d) Submaps that finish while the queue is full are refused and counted; the front end
  // goes on. Every finished submap is either a node or refused.
  const BackendStats& st = tiny.backend->stats();
  EXPECT_GT(st.n_refused_queue, 0U);
  EXPECT_EQ(st.max_queue_depth, static_cast<std::uint32_t>(kBackendQueueSize));
  EXPECT_EQ(st.n_nodes + st.n_refused_queue, tiny.stats.n_submaps_finished);
  EXPECT_EQ(tiny.est.size(), complete.est.size());
}

TEST(BackendSuperloop, ATimeBudgetEndsTheSliceAndTheWorkResumes) {
  // Standing still in the room with every older node a candidate (as in no_alloc_test).
  Config cfg;
  cfg.submap.scans_per_submap = 4;
  cfg.loop.min_path_m = 0.0F;
  ASSERT_TRUE(cfg.validate().is_ok());
  auto fe = std::make_unique<FrontEnd>(cfg, nullptr);
  auto be = std::make_unique<Backend>(cfg);
  auto scan = std::make_unique<Scan2d>();
  sim::make_scan(sim::room_world(), Pose2T<double>(0.2, -0.1, 0.3), 720, 12.0, 0.0, 1, *scan);
  SteppingClock clock(1000);
  SliceBudget b;
  b.clock = &clock;
  b.max_ns = 3500;
  int cut = 0;
  for (int k = 0; k < 12; ++k) {
    for (int j = 0; j < 20; ++j) {
      ImuSample2d s;
      s.t = Timestamp{k * 100000000LL + j * 5000000LL};
      fe->on_imu(s);
    }
    scan->t_start = Timestamp{k * 100000000LL};
    fe->on_scan(*scan);
    be->intake(*fe);
    const std::int64_t used = be->run_slice(*fe, b);
    if (!be->idle()) {
      ++cut;
      // Four polls of the clock, the last one late; each poll may come a chunk late.
      EXPECT_LT(used, 4 * (WorkMeter::kClockPollUnits + kMaxChunkUnits));
    }
  }
  EXPECT_GT(cut, 0);
  while (!be->idle()) {
    (void)be->run_slice(*fe, b);
  }
  EXPECT_GT(be->stats().n_loops, 0U);
  EXPECT_GT(be->stats().n_corrections, 0U);
}

}  // namespace
}  // namespace mss2d
