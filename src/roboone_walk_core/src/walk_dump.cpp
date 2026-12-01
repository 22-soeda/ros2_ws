// 歩行軌道を CSV で吐く。Python 版・JS 版との数値照合
// (tools/compare_walk_engines.py) と、後段 (IK・リプレイ) への受け渡しに使う。
//
// 使い方:
//   walk_dump <sx> <sy> [t_walk=4.5] [t_end=8.0] [dt=0.005] [key=value ...]
// 指令 (歩幅 [m/歩]) のプロファイルは 0.5 <= t < t_walk の間 (sx, sy)、それ以外 0
// (Python 版の既定シナリオと同じ形)。key=value は GaitParams の上書き (下の kKeys にある数値だけ)。
// push_x=<m> / push_y=<m> は踏み出し補正の照合用の押し。t = 2.0 で実機の ξ を計画から
// それだけずらし、以後はずれ e を ė = ωe で伸ばして (着地で計画が付け直した分は引く)、
// 次の周期の xi_fb に e をそのまま渡す (ゲイン 1 の閉ループ)。STEP 以外では e = 0。
// compare_walk_engines.py / walkcore.js と同じ手順。
// 数値は %.17g (往復可能な精度) で出す。

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "roboone_walk_core/walk_engine.hpp"

using roboone_walk_core::GaitParams;
using roboone_walk_core::WalkEngine;
using roboone_walk_core::WalkOutputs;

static bool apply(GaitParams & p, const char * kv)
{
  const struct {const char * name; double * ptr;} kKeys[] = {
    {"ds_time", &p.ds_time}, {"t_step", &p.t_step}, {"foot_spacing", &p.foot_spacing},
    {"swing_height", &p.swing_height}, {"k_dcm", &p.k_dcm},
    {"step_rate_x", &p.step_rate[0]}, {"step_rate_y", &p.step_rate[1]},
  };
  const char * eq = std::strchr(kv, '=');
  if (!eq) {return false;}
  const std::string key(kv, eq - kv);
  for (const auto & k : kKeys) {
    if (key == k.name) {
      *k.ptr = std::atof(eq + 1);
      return true;
    }
  }
  return false;
}

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::fprintf(
      stderr, "usage: %s <sx> <sy> [t_walk=4.5] [t_end=8.0] [dt=0.005] [key=value ...]\n",
      argv[0]);
    return 2;
  }
  const double sx = std::atof(argv[1]);
  const double sy = std::atof(argv[2]);
  // 位置引数は '=' を含まないものだけ数える
  int npos = 0;
  double pos[3] = {4.5, 8.0, 0.005};
  GaitParams p;
  double push[2] = {0.0, 0.0};
  for (int i = 3; i < argc; ++i) {
    if (std::strncmp(argv[i], "push_x=", 7) == 0) {
      push[0] = std::atof(argv[i] + 7);
    } else if (std::strncmp(argv[i], "push_y=", 7) == 0) {
      push[1] = std::atof(argv[i] + 7);
    } else if (std::strchr(argv[i], '=')) {
      if (!apply(p, argv[i])) {
        std::fprintf(stderr, "unknown key: %s\n", argv[i]);
        return 2;
      }
    } else if (npos < 3) {
      pos[npos++] = std::atof(argv[i]);
    }
  }
  const double t_walk = pos[0];
  const double t_end = pos[1];
  const double dt = pos[2];

  WalkEngine eng{p};
  const int n = static_cast<int>(t_end / dt + 0.5);
  const double grow = std::exp(p.omega() * dt);
  roboone_walk_core::Vec2 err{0.0, 0.0}, shift_prev{0.0, 0.0}, fb{0.0, 0.0};
  bool pushed = false;
  std::printf("t,st,ph,sup,sx,sy,xix,xiy,comx,comy,zx,zy,lfx,lfy,lfz,rfx,rfy,rfz\n");
  for (int i = 0; i < n; ++i) {
    const double t = i * dt;
    const bool on = (t >= 0.5 && t < t_walk);
    const WalkOutputs o = eng.update(on ? sx : 0.0, on ? sy : 0.0, dt, false, fb);
    for (int k = 0; k < 2; ++k) {
      err[k] = err[k] * grow - (o.xi_shift[k] - shift_prev[k]);
    }
    shift_prev = o.xi_shift;
    if (!pushed && t >= 2.0) {
      pushed = true;
      err[0] += push[0];
      err[1] += push[1];
    }
    if (o.state != roboone_walk_core::State::STEP) {err = {0.0, 0.0};}
    fb = err;
    std::printf(
      "%.17g,%d,%.17g,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,"
      "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
      o.t, static_cast<int>(o.state), o.phase, o.support, o.step[0], o.step[1],
      o.xi[0], o.xi[1], o.com[0], o.com[1], o.zmp[0], o.zmp[1],
      o.left_foot[0], o.left_foot[1], o.left_foot[2],
      o.right_foot[0], o.right_foot[1], o.right_foot[2]);
  }
  return 0;
}
