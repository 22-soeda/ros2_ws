// 推定 ξ (DCM) と踏み出し補正 — 実測の関節角と IMU から、支持足を基準にした重心と
// ξ = x + ẋ/ω を推定し、歩行計画 (walk_core) へ渡す踏み出し補正 xi_fb を作る。
//
// **ROS を知らない。** 入力は歩行計画の出力・実測姿勢・IMU の姿勢、出力は xi_fb と記録用の
// 中身だけ。motion_selftest [12] が実機なしで符号まで確かめる。
// 設計の原本は docs/imu_biped_walking.pdf §1.2 (支持足を基準にした重心の推定) と §4.5
// (踏み出し)。計画器の側の受け方は roboone_walk_ref/walk_core/engine.py の docstring。
//
// ===========================================================================
// 何を測って何を出すか
// ===========================================================================
// ZMP は測れない（足裏に力センサが無い）。測れるのは関節角（サーボの実測）と IMU の
// 傾き・角速度で、支持足が床に平らに着いているとみなすと、この 2 つから「支持足から
// 見た重心の位置と速度」が出る。ξ はそこから作る。
//
//   位置  足裏中心 -> 重心 のベクトル（Σ_U [mm]）
//           d_U[s] = c_U − f_U[s]
//         f_U は実測の足裏（FK。安定化の補正込み）、c_U は骨盤原点から見た重心
//         （com_offset。計画は骨盤 = 重心とみなすので既定 0）。これを世界の向きへ回す:
//           r_W[s] = R_WU · d_U[s]、  R_WU = R_WB · Ry(−body_pitch)、R_WB = Ry(pitch)·Rx(roll)
//         計画の座標 [m] では
//           x̂_s = foot_plan[s] + (r_W[s].xy + stance_off[s].xy) / 1000
//         stance_off は計画の立位からホーム姿勢の足までのずれ（walk_planner.hpp の
//         walkStanceOffset）。実機の足は計画の足からこれだけずれて置かれている。
//
//   速さ  胴体が回る分（ジャイロ。200Hz）と、関節が動く分（実測の差分。50Hz）の和:
//           v_W[s] = R_WB · (ω_B × d_B[s]) + R_WU · ḋ_U[s]、  d_B = Ry(−body_pitch) · d_U
//         関節の分は、読み出しの間隔で割った差分に LPF (vel_lpf_hz) を掛ける。
//
//   支持足の重み  計画の ZMP を両足の線分へ射影した位置で配る。片足支持なら支持足だけ、
//         両足支持 (ds_time) で ZMP が移る間は按分、立位は半々。
//         **足の位置と重みも delay だけ遅らせた計画から取る**（下の「遅らせた計画と比べる」）。
//         実測は計画より遅れて付いてくるので、計画の着地の直後はまだ実機の遊脚が空中にある。
//         今の計画の支持足で数えると、空中の足を支持足として重心を出してしまう
//
//   ξ̂ = Σ w_s (x̂_s + v_W[s].xy / 1000 / ω)
//
// ===========================================================================
// 計画とのずれ — 遅らせた計画と比べる
// ===========================================================================
// 実機の関節は指令から 45〜140ms 遅れて付いてくる（2026-09-18 の bag。膝だけ速い）。
// 「今」の計画の ξ と比べると、その遅れがそのまま毎歩のずれに見える（横の最高速
// 0.3m/s × 80ms で 24mm）。遅れて付いてくるだけなら倒れる理由にはならないので、
// **delay (τ) だけ遅らせた計画の ξ と比べる**:
//
//     e = ξ̂(t) − [ξ_plan(t − τ) − xi_shift(t − τ) + xi_shift(t)]
//
// ξ̂ の足の位置と重みも t − τ の計画から取るので、ξ̂ は「実機の t − τ の状態」を
// 計画の座標で表したものになり、同じ時刻の計画の ξ と比べることになる。
//
// xi_shift は計画器が着地で ξ を付け直した量の累計（WalkOutputs）。付け直しは推定を
// 使って今の時点でした操作なので、遅らせた計画にも今の分を足しておく（足さないと、
// 付け直した直後の τ の間、同じずれを二重に数える）。e には LPF (lpf_hz) を掛ける。
//
// ===========================================================================
// 計画へ渡す補正
// ===========================================================================
//     xi_fb = gain ⊙ e · e^{ω(τ + dt)}     （1 軸ごとに ±fb_max で飽和、fb_rate で変化を抑える）
//
// e^{ω(τ+dt)} は、測ったずれが「今」の計画の時刻までに伸びる分。実機は τ 遅れて歩いて
// いるので、同じ歩の終わりまでに計画より τ 長くずれが伸びる。dt は、このずれを計画器が
// 使うのが次の周期になる分（1 周期遅れのまま付け直すと e^{ωdt}−1 ≈ 3% が残る）。
//
// **gain の既定は (0, 0)。** その間も推定とずれは出る（/motion/dcm）ので、まず実機で ξ̂ と
// 遅らせた計画の ξ が重なるか（delay・com_offset が合っているか）を見てから gain を上げる。
// 補正を出すのは動歩行の STEP の間だけで、推定が取れない（IMU が古い・実測が古い・
// 片側が読めない）周期は 0 へ戻す（fb_rate で）。静歩行の計画器は xi_fb を使わない。
//
// ★踏み出しで受けられる押しは、着地点のずらしの上限 (gait.yaml の step_clamp_*) を
//   1 歩の伸び e^{ω(Td+Ts)} で割ったくらいしかない（今の gait.yaml で ξ 数 mm。
//   roboone_walk_ref/test/test_walk_core.py の押し試験）。それを超えると着地点が
//   クランプに当たり、付け直した計画ごと発散する（実機なら倒れる）。
#ifndef ROBOONE_MOTION__DCM_ESTIMATOR_HPP_
#define ROBOONE_MOTION__DCM_ESTIMATOR_HPP_

#include <cstdint>
#include <vector>

#include "roboone_motion/body_pose.hpp"
#include "roboone_motion/imu_attitude.hpp"
#include "roboone_motion/side.hpp"
#include "roboone_walk_core/walk_engine.hpp"

namespace roboone_motion
{

namespace rwc = roboone_walk_core;

/// 実行中に変えられる設定（motion_node の dcm.*）。**gain の既定は 0 = 計画へ渡さない。**
struct DcmParams
{
  double gain[2]{0.0, 0.0};     //!< 踏み出し補正のゲイン (x, y)。1 で文書 §4.5 の式どおり
  double delay = 0.08;          //!< [s] 実機が計画から遅れて付いてくる時間 τ
  double lpf_hz = 10.0;         //!< [Hz] ずれ e の 1 次 LPF。0 で素通し
  double vel_lpf_hz = 10.0;     //!< [Hz] 関節の差分で出す速さの 1 次 LPF。0 で素通し
  bool joint_vel = true;        //!< 関節が動く分の速さも足すか（false = ジャイロの分だけ）
  double fb_max = 0.03;         //!< [m] 補正の上限（1 軸）
  double fb_rate = 0.2;         //!< [m/s] 補正の変化の速さの上限
  double com_offset[3]{0.0, 0.0, 0.0};   //!< [mm] Σ_U で骨盤原点から見た重心
  double meas_timeout = 0.1;    //!< [s] 実測がこれより古ければ推定しない
  double imu_timeout = 0.1;     //!< [s] IMU がこれより古ければ推定しない

  bool anyGain() const {return gain[0] != 0.0 || gain[1] != 0.0;}
};

class DcmEstimator
{
public:
  /// omega: 計画の ω = √(g/z_c)。stance_off: walkStanceOffset() [mm]。body_pitch [rad]。
  void configure(double omega, const rk::Vec3 stance_off[kNumSide], double body_pitch);
  void setParams(const DcmParams & p) {p_ = p;}
  const DcmParams & params() const {return p_;}

  struct Input
  {
    double now = 0.0;                        //!< [s] steady_clock（stamp・IMU と同じ時計）
    double dt = 0.005;                       //!< [s] 制御周期
    const rwc::WalkOutputs * walk = nullptr; //!< この周期の計画（null = 回していない）
    //! 実測姿勢（null = 取れない）。足裏は Σ_U [mm]（PoseCodec::decode の影）
    const BodyPose * meas = nullptr;
    bool side_read[kNumSide]{false, false};  //!< その側の実測が読めているか
    std::uint64_t seq[kNumSide]{0, 0};       //!< 読み出しの通番（ServoBank::states）
    double stamp[kNumSide]{0.0, 0.0};        //!< その読み出しの時刻 [s]（steady）
    const Attitude * att = nullptr;          //!< null = IMU がまだ来ていない
    double att_age = 1e9;                    //!< [s] 最後の IMU サンプルからの経過
  };

  struct Output
  {
    bool valid = false;           //!< 推定できたか（IMU と両側の実測が新しい）
    bool active = false;          //!< 補正を計画へ出す条件か（gain ≠ 0・STEP・valid）
    double w[kNumSide]{0.5, 0.5}; //!< 支持足の重み
    rwc::Vec2 com{0.0, 0.0};      //!< 推定した重心 x̂（計画の座標 [m]）
    rwc::Vec2 vel{0.0, 0.0};      //!< 推定した重心の速さ ẋ̂ [m/s]
    rwc::Vec2 vel_rot{0.0, 0.0};  //!< そのうち胴体の回転（ジャイロ）の分 [m/s]
    rwc::Vec2 vel_joint{0.0, 0.0};  //!< そのうち関節が動く分 [m/s]
    rwc::Vec2 xi{0.0, 0.0};       //!< 推定した ξ̂ [m]
    rwc::Vec2 xi_ref{0.0, 0.0};   //!< 遅らせた計画の ξ（付け直し込み）[m]
    rwc::Vec2 err{0.0, 0.0};      //!< ずれ e = ξ̂ − xi_ref（LPF 後）[m]
    rwc::Vec2 fb{0.0, 0.0};       //!< 計画へ渡す補正 xi_fb [m]
  };

  const Output & update(const Input & in);
  const Output & output() const {return out_;}
  /// 推定をやり直す（履歴・LPF・補正を捨てる）。
  void reset();

private:
  DcmParams p_;
  double omega_ = 6.0;
  double body_pitch_ = 0.0;
  rk::Vec3 stance_off_[kNumSide]{};

  /// 遅らせて使う計画の 1 周期ぶん
  struct PlanSample
  {
    rwc::Vec2 xi{0.0, 0.0};       //!< ξ_plan − xi_shift
    rwc::Vec2 foot[kNumSide]{};   //!< 足の位置 [kRight], [kLeft]（計画の世界座標）
    rwc::Vec2 zmp{0.0, 0.0};
  };
  //! 遅らせた計画の履歴。制御周期ごとに 1 つ積む
  std::vector<PlanSample> hist_;
  std::size_t hist_head_ = 0;   //!< 次に書く位置
  std::size_t hist_n_ = 0;      //!< 積んである数

  // 関節の差分で出す速さ（側ごと）
  bool have_prev_[kNumSide]{false, false};
  std::uint64_t last_seq_[kNumSide]{0, 0};
  double last_stamp_[kNumSide]{0.0, 0.0};
  rk::Vec3 prev_d_[kNumSide]{};
  rk::Vec3 vjoint_[kNumSide]{};   //!< ḋ_U [mm/s]（LPF 後）

  bool err_init_ = false;
  Output out_;
};

}  // namespace roboone_motion

#endif  // ROBOONE_MOTION__DCM_ESTIMATOR_HPP_
