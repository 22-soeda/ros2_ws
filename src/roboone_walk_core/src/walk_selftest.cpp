// walk_core C++ 版の自己検算。roboone_walk_ref/test/test_walk_core.py の
// 主要な検査を C++ 側でも回す (数値の Python 一致は compare_walk_engines.py)。
// 指令は歩幅 [m/歩]。数値は既定の T = 0.60 s で旧速度指令を換算したもの (0.10 m/s = 0.06 m)。

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "roboone_walk_core/walk_engine.hpp"

using namespace roboone_walk_core;  // NOLINT

static int g_failures = 0;

#define CHECK(cond, ...) \
  do { \
    if (!(cond)) { \
      ++g_failures; \
      std::printf("FAIL %s:%d  %s  ", __FILE__, __LINE__, #cond); \
      std::printf(__VA_ARGS__); \
      std::printf("\n"); \
    } \
  } while (0)

static const double DT = 0.005;

static std::vector<WalkOutputs> run(WalkEngine & e, double sx, double sy,
                                    double t_walk, double t_end)
{
  std::vector<WalkOutputs> outs;
  const int n = static_cast<int>(t_end / DT + 0.5);
  outs.reserve(n);
  for (int i = 0; i < n; ++i) {
    const double t = i * DT;
    const bool on = (t >= 0.5 && t < t_walk);
    outs.push_back(e.update(on ? sx : 0.0, on ? sy : 0.0, DT));
  }
  return outs;
}

// 全方向: 完走して足が揃い、ξ が中点に来る。足は交差しない
static void test_converges()
{
  const GaitParams p;
  const double cases[][2] = {
    {0.06, 0.0}, {0.09, 0.0}, {-0.06, 0.0},
    {0.0, 0.036}, {0.0, -0.036}, {0.048, 0.03}, {-0.048, -0.03},
  };
  for (const auto & c : cases) {
    WalkEngine e;
    const auto outs = run(e, c[0], c[1], 4.5, 8.5);
    const WalkOutputs & o = outs.back();
    CHECK(o.state == State::IDLE, "cmd=(%g,%g) state=%s", c[0], c[1], to_string(o.state));
    const double gap_y = o.left_foot[1] - o.right_foot[1];
    const double gap_x = o.left_foot[0] - o.right_foot[0];
    CHECK(std::abs(gap_y - p.foot_spacing) < 1e-3, "gap_y=%g", gap_y);
    CHECK(std::abs(gap_x) < 1e-3, "gap_x=%g", gap_x);
    const double mx = (o.left_foot[0] + o.right_foot[0]) / 2;
    const double my = (o.left_foot[1] + o.right_foot[1]) / 2;
    CHECK(std::abs(o.xi[0] - mx) < 2e-3 && std::abs(o.xi[1] - my) < 2e-3,
          "xi=(%g,%g) mid=(%g,%g)", o.xi[0], o.xi[1], mx, my);
    for (const auto & oo : outs) {
      CHECK(std::isfinite(oo.xi[0]) && std::isfinite(oo.xi[1]), "NaN at t=%g", oo.t);
      CHECK(oo.left_foot[1] - oo.right_foot[1] > 0.03,
            "feet crossed at t=%g (cmd %g,%g)", oo.t, c[0], c[1]);
    }
  }
}

// 決定性: 同じ入力列で同じ出力列
static void test_deterministic()
{
  WalkEngine a, b;
  for (int i = 0; i < 1200; ++i) {
    const double t = i * DT;
    const double sx = 0.048 * std::sin(t);
    const double sy = 0.024 * std::cos(1.3 * t);
    const auto oa = a.update(sx, sy, DT);
    const auto ob = b.update(sx, sy, DT);
    CHECK(oa.xi == ob.xi && oa.com == ob.com && oa.left_foot == ob.left_foot,
          "diverged at i=%d", i);
  }
}

// 着地点がクランプ域 (式 11) に収まる
static void test_clamp()
{
  const GaitParams p;
  WalkEngine e;
  for (int i = 0; i < 1600; ++i) {
    const double t = i * DT;
    const bool flip = (static_cast<int>(t * 2) % 2) == 0;
    e.update(flip ? 0.09 : -0.09, flip ? 0.048 : -0.048, DT);
  }
  int walked = 0;
  for (const auto & r : e.steps()) {
    if (!r.p_land || !r.p_nom) continue;
    ++walked;
    CHECK(std::abs((*r.p_land)[0] - (*r.p_nom)[0]) <= p.step_clamp_x + 1e-9,
          "step %d dx", r.step_idx);
    const double dy = (*r.p_land)[1] - (*r.p_nom)[1];
    CHECK(dy >= -p.step_clamp_out - 1e-9 && dy <= p.step_clamp_out + 1e-9,
          "step %d dy=%g", r.step_idx, dy);
  }
  CHECK(walked > 5, "walked=%d", walked);
}

// 両足支持 (ds_time > 0): 完走して ξ が中点に来る。両足支持の間は support=0・両足接地で、
// ZMP は両足を結ぶ線分の上。両足支持は毎回 Td ちょうど
static void test_double_support()
{
  GaitParams p;
  p.ds_time = 0.4;
  const double cases[][2] = {
    {0.06, 0.0}, {-0.06, 0.0}, {0.0, 0.024}, {0.0, -0.024}, {0.048, 0.015}, {0.0, 0.0},
  };
  const int n_ds = static_cast<int>(std::lround(p.ds_time / DT));
  for (const auto & c : cases) {
    WalkEngine e{p};
    const auto outs = run(e, c[0], c[1], 4.5, 12.0);
    const WalkOutputs & o = outs.back();
    CHECK(o.state == State::IDLE, "ds cmd=(%g,%g) state=%s", c[0], c[1], to_string(o.state));
    const double mx = (o.left_foot[0] + o.right_foot[0]) / 2;
    const double my = (o.left_foot[1] + o.right_foot[1]) / 2;
    CHECK(std::abs(o.xi[0] - mx) < 2e-3 && std::abs(o.xi[1] - my) < 2e-3,
          "ds xi=(%g,%g) mid=(%g,%g)", o.xi[0], o.xi[1], mx, my);
    CHECK(std::abs(o.left_foot[1] - o.right_foot[1] - p.foot_spacing) < 1e-3, "ds gap");
    for (const auto & r : e.steps()) {
      CHECK(!r.clamped, "ds cmd=(%g,%g) step %d clamped", c[0], c[1], r.step_idx);
    }
    int run_len = 0, runs = 0;
    for (const auto & oo : outs) {
      CHECK(std::isfinite(oo.xi[0]) && std::isfinite(oo.xi[1]), "ds NaN at t=%g", oo.t);
      if (oo.double_support) {
        CHECK(oo.support == 0 && oo.phase == 0.0, "ds support/phase at t=%g", oo.t);
        CHECK(oo.left_foot[2] == 0.0 && oo.right_foot[2] == 0.0, "ds feet up at t=%g", oo.t);
        const double ax = oo.left_foot[0], ay = oo.left_foot[1];
        const double bx = oo.right_foot[0] - ax, by = oo.right_foot[1] - ay;
        const double u = ((oo.zmp[0] - ax) * bx + (oo.zmp[1] - ay) * by) / (bx * bx + by * by);
        const double d = std::hypot(oo.zmp[0] - (ax + u * bx), oo.zmp[1] - (ay + u * by));
        CHECK(d < 1e-9 && u > -1e-9 && u < 1.0 + 1e-9, "ds zmp off segment at t=%g", oo.t);
        ++run_len;
      } else if (run_len > 0) {
        CHECK(run_len == n_ds, "ds run %d ticks (want %d)", run_len, n_ds);
        run_len = 0;
        ++runs;
      }
    }
    if (c[0] != 0.0 || c[1] != 0.0) {
      CHECK(runs >= 4, "ds cmd=(%g,%g) runs=%d", c[0], c[1], runs);
    }
  }
}

// ESTOP: 凍結し、解除は reset のみ
static void test_estop()
{
  WalkEngine e;
  for (int i = 0; i < 200; ++i) e.update(0.06, 0.0, DT);
  const auto o1 = e.update(0.06, 0.0, DT, true);
  const auto o2 = e.update(0.06, 0.0, DT, false);
  CHECK(o1.state == State::ESTOP && o2.state == State::ESTOP, "estop latch");
  CHECK(o1.left_foot == o2.left_foot && o1.xi == o2.xi, "estop freeze");
}

// 踏み出し補正 (xi_fb)。test_walk_core.py の _run_push と同じ理想化した押し試験:
// 実機の ξ = 計画の ξ + e、e は ė = ωe で伸び、着地の付け直し (xi_shift の増分) だけ減る。
// 戻り値: 最後の出力。worst に |e| の最大
static WalkOutputs runPush(double k, const Vec2 & push, const GaitParams & p, double & worst)
{
  WalkEngine e{p};
  const double grow = std::exp(p.omega() * DT);
  Vec2 err{0.0, 0.0}, prev{0.0, 0.0}, fb{0.0, 0.0};
  bool pushed = false;
  worst = 0.0;
  WalkOutputs o;
  for (int i = 0; i < static_cast<int>(9.0 / DT); ++i) {
    const double t = i * DT;
    o = e.update((t >= 0.5 && t < 5.0) ? 0.028 : 0.0, 0.0, DT, false, fb);
    for (int j = 0; j < 2; ++j) {err[j] = err[j] * grow - (o.xi_shift[j] - prev[j]);}
    prev = o.xi_shift;
    if (!pushed && t >= 2.0) {
      pushed = true;
      err[0] += push[0];
      err[1] += push[1];
    }
    if (o.state != State::STEP) {err = {0.0, 0.0};}
    fb = {k * err[0], k * err[1]};
    worst = std::max(worst, std::hypot(err[0], err[1]));
    if (worst > 1.0) {break;}
  }
  return o;
}

static void test_step_feedback()
{
  // xi_fb = (0, 0) は純 FF と 1 ビットも変わらない
  {
    GaitParams p;
    p.ds_time = 0.2;
    WalkEngine a{p}, b{p};
    for (int i = 0; i < 1600; ++i) {
      const double t = i * DT;
      const bool on = t >= 0.5 && t < 4.5;
      const auto oa = a.update(on ? 0.048 : 0.0, on ? 0.015 : 0.0, DT);
      const auto ob = b.update(on ? 0.048 : 0.0, on ? 0.015 : 0.0, DT, false, Vec2{0.0, 0.0});
      CHECK(oa.xi == ob.xi && oa.left_foot == ob.left_foot && oa.right_foot == ob.right_foot,
            "xi_fb=0 differs at t=%g", t);
      CHECK(ob.xi_shift == (Vec2{0.0, 0.0}), "xi_shift moved at t=%g", t);
    }
  }
  // 押し: 補正ありなら受けきって止まり、補正なしは発散する
  const double pushes[][2] = {{0.002, 0.0}, {-0.002, 0.0}, {0.0, 0.0015}, {0.0, -0.0015}};
  for (double ds : {0.0, 0.05}) {
    GaitParams p;
    p.t_step = 0.35;
    p.ds_time = ds;
    for (const auto & pu : pushes) {
      double worst = 0.0;
      const WalkOutputs o = runPush(1.0, Vec2{pu[0], pu[1]}, p, worst);
      CHECK(o.state == State::IDLE && worst < 0.03,
            "push (%g,%g) ds=%g: state=%s worst=%g", pu[0], pu[1], ds, to_string(o.state), worst);
      CHECK(std::abs(o.left_foot[1] - o.right_foot[1] - p.foot_spacing) < 1e-3,
            "push (%g,%g) ds=%g: feet not aligned", pu[0], pu[1], ds);
      double worst0 = 0.0;
      runPush(0.0, Vec2{pu[0], pu[1]}, p, worst0);
      CHECK(worst0 > 0.3, "push (%g,%g) ds=%g: pure FF did not diverge (%g)",
            pu[0], pu[1], ds, worst0);
    }
  }
}

int main()
{
  test_converges();
  test_deterministic();
  test_clamp();
  test_estop();
  test_double_support();
  test_step_feedback();
  if (g_failures == 0) {
    std::printf("walk_selftest: all OK\n");
    return 0;
  }
  std::printf("walk_selftest: %d failure(s)\n", g_failures);
  return 1;
}
