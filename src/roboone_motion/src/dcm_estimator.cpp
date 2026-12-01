#include "roboone_motion/dcm_estimator.hpp"

#include <algorithm>
#include <cmath>

namespace roboone_motion
{

namespace
{

constexpr std::size_t kHistLen = 256;   //!< 履歴の長さ（200Hz で 1.28s。delay の上限より長く）

double clamp(double v, double lo, double hi) {return v < lo ? lo : (v > hi ? hi : v);}

/// 1 次 LPF の係数。hz <= 0 なら素通し (1)。
double lpfAlpha(double hz, double dt)
{
  if (hz <= 0.0 || dt <= 0.0) {return 1.0;}
  return 1.0 - std::exp(-2.0 * M_PI * hz * dt);
}

}  // namespace

void DcmEstimator::configure(
  double omega, const rk::Vec3 stance_off[kNumSide], double body_pitch)
{
  omega_ = omega > 1e-6 ? omega : 6.0;
  body_pitch_ = body_pitch;
  for (int s = 0; s < kNumSide; ++s) {
    stance_off_[s] = stance_off[s];
  }
  reset();
}

void DcmEstimator::reset()
{
  hist_.assign(kHistLen, PlanSample{});
  hist_head_ = 0;
  hist_n_ = 0;
  for (int s = 0; s < kNumSide; ++s) {
    have_prev_[s] = false;
    last_seq_[s] = 0;
    last_stamp_[s] = 0.0;
    prev_d_[s] = rk::Vec3{};
    vjoint_[s] = rk::Vec3{};
  }
  err_init_ = false;
  out_ = Output{};
}

const DcmEstimator::Output & DcmEstimator::update(const Input & in)
{
  const double dt = in.dt > 0.0 ? in.dt : 0.005;
  const double max_step = std::max(0.0, p_.fb_rate) * dt;
  auto relaxFb = [&]() {
      // 補正は fb_rate で 0 へ戻す（着地点が跳ばないように）
      for (int k = 0; k < 2; ++k) {
        out_.fb[k] -= clamp(out_.fb[k], -max_step, max_step);
      }
    };

  out_.valid = false;
  out_.active = false;
  if (!in.walk) {
    // 歩行計画を回していない（技・脱力・武装中）。履歴を捨て、次に回り始めたら積み直す
    hist_n_ = 0;
    err_init_ = false;
    relaxFb();
    return out_;
  }
  const rwc::WalkOutputs & w = *in.walk;

  // --- 遅らせた計画（ξ は付け直しの今の分を足す。足の位置と重みもこの時刻）-------
  {
    PlanSample & h = hist_[hist_head_];
    h.xi = {w.xi[0] - w.xi_shift[0], w.xi[1] - w.xi_shift[1]};
    h.foot[kRight] = {w.right_foot[0], w.right_foot[1]};
    h.foot[kLeft] = {w.left_foot[0], w.left_foot[1]};
    h.zmp = w.zmp;
  }
  hist_head_ = (hist_head_ + 1) % kHistLen;
  hist_n_ = std::min(hist_n_ + 1, kHistLen);
  const std::size_t lag = std::min<std::size_t>(
    static_cast<std::size_t>(std::lround(clamp(p_.delay, 0.0, 1.0) / dt)), hist_n_ - 1);
  const PlanSample & old = hist_[(hist_head_ + kHistLen - 1 - lag) % kHistLen];
  out_.xi_ref = {old.xi[0] + w.xi_shift[0], old.xi[1] + w.xi_shift[1]};

  // --- 支持足の重み: 計画の ZMP を両足 (L -> R) の線分へ射影 ---------------------
  {
    const double ax = old.foot[kLeft][0], ay = old.foot[kLeft][1];
    const double bx = old.foot[kRight][0] - ax, by = old.foot[kRight][1] - ay;
    const double den = bx * bx + by * by;
    const double u = den <= 0.0 ? 0.5 :
      clamp(((old.zmp[0] - ax) * bx + (old.zmp[1] - ay) * by) / den, 0.0, 1.0);
    out_.w[kLeft] = 1.0 - u;
    out_.w[kRight] = u;
  }

  // --- 推定できるか ------------------------------------------------------------
  const bool imu_ok = in.att && in.att->valid && in.att_age <= p_.imu_timeout;
  bool meas_ok = in.meas != nullptr;
  for (int s = 0; s < kNumSide && meas_ok; ++s) {
    meas_ok = in.side_read[s] && in.seq[s] > 0 && in.now - in.stamp[s] <= p_.meas_timeout;
  }
  if (!imu_ok || !meas_ok) {
    relaxFb();
    return out_;
  }

  // --- 支持足から見た重心の位置と速さ ------------------------------------------
  const Attitude & a = *in.att;
  const rk::Mat3 r_wb = rk::rotY(a.pitch) * rk::rotX(a.roll);
  const rk::Mat3 r_bu = rk::rotY(-body_pitch_);      // p_B = Ry(-ψ) p_U (body_pose.hpp)
  const rk::Mat3 r_wu = r_wb * r_bu;
  const rk::Vec3 gyro{a.gyro[0], a.gyro[1], a.gyro[2]};
  const rk::Vec3 c_u{p_.com_offset[0], p_.com_offset[1], p_.com_offset[2]};
  const rwc::Vec2 * foot_plan = old.foot;      // [kRight], [kLeft]。遅らせた計画の足

  rwc::Vec2 com{0.0, 0.0}, v_rot{0.0, 0.0}, v_joint{0.0, 0.0};
  for (int s = 0; s < kNumSide; ++s) {
    const rk::Vec3 d_u = c_u - in.meas->foot[s].p;

    // 関節が動く分: 新しい読み出しのときだけ差分を取る（読み出しは 50Hz）
    if (in.seq[s] != last_seq_[s]) {
      const double gap = in.stamp[s] - last_stamp_[s];
      if (have_prev_[s] && gap > 1e-4 && gap < 0.2) {
        const rk::Vec3 raw = (d_u - prev_d_[s]) * (1.0 / gap);
        const double al = lpfAlpha(p_.vel_lpf_hz, gap);
        vjoint_[s] = vjoint_[s] + (raw - vjoint_[s]) * al;
      } else {
        vjoint_[s] = rk::Vec3{};
      }
      prev_d_[s] = d_u;
      last_seq_[s] = in.seq[s];
      last_stamp_[s] = in.stamp[s];
      have_prev_[s] = true;
    }

    const rk::Vec3 r_w = r_wu * d_u;
    const rk::Vec3 vr = r_wb * gyro.cross(r_bu * d_u);            // [mm/s]
    const rk::Vec3 vj = p_.joint_vel ? r_wu * vjoint_[s] : rk::Vec3{};
    const double ws = out_.w[s];
    com[0] += ws * (foot_plan[s][0] + (r_w.x + stance_off_[s].x) / 1000.0);
    com[1] += ws * (foot_plan[s][1] + (r_w.y + stance_off_[s].y) / 1000.0);
    v_rot[0] += ws * vr.x / 1000.0;
    v_rot[1] += ws * vr.y / 1000.0;
    v_joint[0] += ws * vj.x / 1000.0;
    v_joint[1] += ws * vj.y / 1000.0;
  }
  out_.com = com;
  out_.vel_rot = v_rot;
  out_.vel_joint = v_joint;
  for (int k = 0; k < 2; ++k) {
    out_.vel[k] = v_rot[k] + v_joint[k];
    out_.xi[k] = com[k] + out_.vel[k] / omega_;
  }
  out_.valid = true;

  // --- ずれと補正 --------------------------------------------------------------
  const double al = lpfAlpha(p_.lpf_hz, dt);
  for (int k = 0; k < 2; ++k) {
    const double raw = out_.xi[k] - out_.xi_ref[k];
    out_.err[k] = err_init_ ? out_.err[k] + (raw - out_.err[k]) * al : raw;
  }
  err_init_ = true;

  out_.active = p_.anyGain() && w.state == rwc::State::STEP;
  const double grow = std::exp(omega_ * (clamp(p_.delay, 0.0, 1.0) + dt));
  for (int k = 0; k < 2; ++k) {
    const double target = out_.active ?
      clamp(p_.gain[k] * out_.err[k] * grow, -p_.fb_max, p_.fb_max) : 0.0;
    out_.fb[k] += clamp(target - out_.fb[k], -max_step, max_step);
  }
  return out_;
}

}  // namespace roboone_motion
