// 関節ごとの指令の遅らせ — 速い関節の指令を数周期だけ遅らせて、関節ごとの遅れをそろえる。
//
// **ROS を知らない。** 入力はサーボへ送る直前の生カウントと関節角だけ。motion_selftest
// から実機なしで確かめられる。
//
// ===========================================================================
// 何のためのものか
// ===========================================================================
// サーボの位置制御は P だけなので、指令から実際の角までの遅れはおよそ 1/P で決まり、
// 関節ごとに違う（P が同じでも、軸に掛かる慣性と荷重が違えば違う）。遅れが関節ごとに
// 違うと、足先の軌道は指令の形のまま遅れるのではなく、**形が崩れる**。たとえば膝だけ
// 速く股ピッチが遅いと、遊脚は計画より前へ出て着地する。
//
// MuJoCo のシミュレーション（2026-12-27、全関節 P 128）では、遅れは股ピッチ 45 ms・
// 股ロール 40 ms・股ヨー 30〜35 ms・膝 40〜45 ms・足首ピッチ 50 ms・足首ロール 45 ms。
// 膝の指令を 10 ms 遅らせ、股ロールの先回り（load_ff.hpp の HipRollFf）2 deg と合わせると、
// 進んだ距離が計画の 147 % から 102 % になった。遅らせを 5 ms にすると 118 %、15 ms で 87 %。
//
// ===========================================================================
// やり方と限界
// ===========================================================================
//   * 送った指令を脚ごとに覚えておき、関節ごとに「何周期前に送るはずだった値」へ
//     差し替える。遅らせは周期に丸める（200 Hz なら 5 ms 刻み。10 ms = 2 周期）。
//   * 足首は 2 つのサーボが並列リンクで両方の角に効くので、**2 軸まとめて**遅らせる。
//     ほかの軸はサーボ角が自分の関節角だけで決まるので、カウントを遅らせることは
//     関節角を遅らせることと同じ。
//   * 腕は触らない。
//   * 送らなかった周期（IK で解けない等）は覚えない。脱力したら履歴を捨てる（reset）。
//   * 履歴が溜まるまで（脱力の直後）は、溜まっているいちばん古い値を使う。
//   * 既定は全部 0 で、そのときは何もしない（今までと同じ動き）。
#ifndef ROBOONE_MOTION__COMMAND_DELAY_HPP_
#define ROBOONE_MOTION__COMMAND_DELAY_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

#include "roboone_kinematics/leg_kinematics.hpp"
#include "roboone_motion/side.hpp"

namespace roboone_motion
{

namespace rk = roboone_kinematics;

/// [ms] 関節ごとの遅らせ。実行中に変えられる。**既定は 0**（今までと同じ動き）。
struct CmdDelayParams
{
  double hip_pitch = 0.0;
  double hip_roll = 0.0;
  double hip_yaw = 0.0;
  double knee = 0.0;
  double ankle = 0.0;   //!< 足首の 2 軸まとめて
};

class CommandDelay
{
public:
  //! 遅らせの上限 [周期]。200 Hz で 200 ms
  static constexpr int kMaxTicks = 40;

  /// 遅らせを周期に丸めて決める。履歴は捨てない（実行中に変えても跳ねない）。
  void configure(double loop_hz, const CmdDelayParams & p)
  {
    const double ms[rk::kNumJoints] = {
      p.hip_pitch, p.hip_roll, p.hip_yaw, p.knee, p.ankle, p.ankle};
    for (std::size_t j = 0; j < rk::kNumJoints; ++j) {
      const int n = static_cast<int>(std::lround(std::max(0.0, ms[j]) * loop_hz / 1000.0));
      ticks_[j] = std::min(n, kMaxTicks);
    }
  }

  void reset()
  {
    for (int s = 0; s < kNumSide; ++s) {hist_[s].clear();}
  }

  /// どれか 1 軸でも遅らせるか。
  bool active() const
  {
    return std::any_of(ticks_, ticks_ + rk::kNumJoints, [](int n) {return n > 0;});
  }

  /// [周期] 関節 j の遅らせ（記録用）。
  int ticks(std::size_t j) const {return ticks_[j];}

  /// counts（脚 6 軸 → 腕の順）と theta（脚 6 軸）の脚の分を、遅らせた値に差し替える。
  void apply(int side, std::vector<int16_t> & counts, double theta[rk::kNumJoints])
  {
    if (!active() || counts.size() < rk::kNumJoints) {return;}
    std::deque<Sample> & h = hist_[side];
    Sample now;
    for (std::size_t j = 0; j < rk::kNumJoints; ++j) {
      now.count[j] = counts[j];
      now.theta[j] = theta[j];
    }
    h.push_back(now);
    while (h.size() > static_cast<std::size_t>(kMaxTicks + 1)) {h.pop_front();}

    const int newest = static_cast<int>(h.size()) - 1;
    for (std::size_t j = 0; j < rk::kNumJoints; ++j) {
      const Sample & past = h[newest - std::min(ticks_[j], newest)];
      counts[j] = past.count[j];
      theta[j] = past.theta[j];
    }
  }

private:
  struct Sample
  {
    int16_t count[rk::kNumJoints];
    double theta[rk::kNumJoints];
  };
  std::deque<Sample> hist_[kNumSide];
  int ticks_[rk::kNumJoints]{0, 0, 0, 0, 0, 0};
};

}  // namespace roboone_motion

#endif  // ROBOONE_MOTION__COMMAND_DELAY_HPP_
