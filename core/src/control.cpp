#include "slosh/control.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/Dense>

#include "slosh/status.hpp"

namespace slosh {
namespace {

constexpr int kRed = 6;

Eigen::Matrix<double, kRed, 1> reduced_state(const VecX& x) {
  Eigen::Matrix<double, kRed, 1> r;
  r << stack_pitch_rad(x), stack_pitch_rate_rad_s(x), x[3], x[11], x[7], x[15];
  return r;
}

Eigen::Matrix<double, kRed, 1> reduced_derivative(const VecX& deriv) {
  Eigen::Matrix<double, kRed, 1> r;
  r << 0.5 * (deriv[2] + deriv[6]), 0.5 * (deriv[10] + deriv[14]), deriv[3], deriv[11], deriv[7],
      deriv[15];
  return r;
}

VecX apply_reduced_perturbation(const VecX& base, const Eigen::Matrix<double, kRed, 1>& delta) {
  VecX x = base;
  x[2] += delta(0);
  x[6] += delta(0);
  x[10] += delta(1);
  x[14] += delta(1);
  x[3] += delta(2);
  x[11] += delta(3);
  x[7] += delta(4);
  x[15] += delta(5);
  return x;
}

ControlCommand with_common_torque(ControlCommand base, double torque) {
  base.torque_1_nm += 0.5 * torque;
  base.torque_2_nm += 0.5 * torque;
  return base;
}

}  // namespace

ControllerKind controller_kind_from_string(const std::string& name) {
  if (name == "manual") {
    return ControllerKind::kManual;
  }
  if (name == "pd") {
    return ControllerKind::kPd;
  }
  if (name == "mpc") {
    return ControllerKind::kMpc;
  }
  throw InputError("unknown controller: " + name);
}

Controller::Controller(ControllerKind kind, const PdGains& pd, const MpcConfig& mpc)
    : kind_(kind), pd_(pd), mpc_(mpc) {
  require(pd_.torque_limit_nm > 0.0, "PD torque limit must be positive");
  require(mpc_.horizon >= 2 && mpc_.horizon <= 40, "MPC horizon must be in [2, 40]");
  require(mpc_.dt_s > 0.0, "MPC dt must be positive");
  require(mpc_.torque_limit_nm > 0.0, "MPC torque limit must be positive");
}

ControlCommand Controller::pd_command(const VecX& state) const {
  ControlCommand u;
  const double torque =
      std::clamp(-pd_.kp_nm_rad * stack_pitch_rad(state) - pd_.kd_nm_s_rad * stack_pitch_rate_rad_s(state),
                 -pd_.torque_limit_nm, pd_.torque_limit_nm);
  return with_common_torque(u, torque);
}

ControlCommand Controller::mpc_command(const StackConfig& plant, const VecX& state,
                                       const ControlCommand& manual) {
  const int n = mpc_.horizon;
  const double dt = mpc_.dt_s;
  const auto x0 = reduced_state(state);

  Eigen::Matrix<double, kRed, kRed> a = Eigen::Matrix<double, kRed, kRed>::Zero();
  Eigen::Matrix<double, kRed, 1> b;
  constexpr double kEps = 1.0e-5;
  // Linearize about the commanded settling thrust. Using a zero command would
  // drop orbital effective gravity to ~0 and freeze the pendulum model.
  ControlCommand trim = manual;
  trim.torque_1_nm = 0.0;
  trim.torque_2_nm = 0.0;
  const VecX f0 = dynamics_derivative(plant, state, trim);
  const auto r0 = reduced_derivative(f0);
  const auto r_now = reduced_state(state);
  for (int j = 0; j < kRed; ++j) {
    Eigen::Matrix<double, kRed, 1> delta = Eigen::Matrix<double, kRed, 1>::Zero();
    delta(j) = kEps;
    const VecX fp = dynamics_derivative(plant, apply_reduced_perturbation(state, delta), trim);
    const VecX fm = dynamics_derivative(plant, apply_reduced_perturbation(state, -delta), trim);
    a.col(j) = (reduced_derivative(fp) - reduced_derivative(fm)) / (2.0 * kEps);
  }
  ControlCommand plus = with_common_torque(trim, kEps);
  ControlCommand minus = with_common_torque(trim, -kEps);
  const VecX fp = dynamics_derivative(plant, state, plus);
  const VecX fm = dynamics_derivative(plant, state, minus);
  b = (reduced_derivative(fp) - reduced_derivative(fm)) / (2.0 * kEps);

  // Affine Euler step about the current operating point:
  // r+ = r + dt * (r0 + A (r - r_now) + B u)
  //    = Ad r + Bd u + dt (r0 - A r_now)
  // Third-order Taylor discretization of the affine model over one MPC step.
  const Eigen::Matrix<double, kRed, kRed> a2 = a * a;
  const Eigen::Matrix<double, kRed, kRed> a3 = a2 * a;
  const Eigen::Matrix<double, kRed, kRed> ad =
      Eigen::Matrix<double, kRed, kRed>::Identity() + dt * a + 0.5 * dt * dt * a2 +
      (dt * dt * dt / 6.0) * a3;
  const Eigen::Matrix<double, kRed, 1> bd =
      (dt * Eigen::Matrix<double, kRed, kRed>::Identity() + 0.5 * dt * dt * a +
       (dt * dt * dt / 6.0) * a2) *
      b;
  const Eigen::Matrix<double, kRed, 1> affine =
      (dt * Eigen::Matrix<double, kRed, kRed>::Identity() + 0.5 * dt * dt * a +
       (dt * dt * dt / 6.0) * a2) *
      (r0 - a * r_now);

  Eigen::Matrix<double, kRed, kRed> q = Eigen::Matrix<double, kRed, kRed>::Zero();
  q(0, 0) = mpc_.q_pitch;
  q(1, 1) = mpc_.q_rate;
  q(2, 2) = mpc_.q_slosh;
  q(3, 3) = mpc_.q_slosh_rate;
  q(4, 4) = mpc_.q_slosh;
  q(5, 5) = mpc_.q_slosh_rate;

  // Finite-horizon Riccati recursion on the affine model
  // r+ = Ad r + Bd u + affine.
  Eigen::Matrix<double, kRed, kRed> p = q;
  Eigen::Matrix<double, kRed, 1> svec = Eigen::Matrix<double, kRed, 1>::Zero();
  Eigen::Matrix<double, 1, kRed> gain = Eigen::Matrix<double, 1, kRed>::Zero();
  double feedforward = 0.0;
  bool riccati_ok = true;
  for (int k = n - 1; k >= 0; --k) {
    const double h = (bd.transpose() * p * bd)(0, 0) + mpc_.r_torque;
    if (!(h > 0.0) || !std::isfinite(h)) {
      riccati_ok = false;
      break;
    }
    gain = (bd.transpose() * p * ad) / h;
    feedforward = (bd.transpose() * (p * affine + svec))(0, 0) / h;
    const Eigen::Matrix<double, kRed, kRed> p_next = p;
    const Eigen::Matrix<double, kRed, 1> s_next = svec;
    p = q + ad.transpose() * p_next * ad -
        (ad.transpose() * p_next * bd) * gain;
    svec = (ad - bd * gain).transpose() * (p_next * affine + s_next);
  }
  const double first_u =
      std::clamp(-(gain * x0)(0, 0) - feedforward, -mpc_.torque_limit_nm, mpc_.torque_limit_nm);
  if (!riccati_ok || !std::isfinite(first_u)) {
    status_.mpc_ok = false;
    status_.applied = ControllerKind::kPd;
    status_.message = "MPC solver failed; fell back to PD";
    return pd_command(state);
  }
  status_.mpc_ok = true;
  status_.applied = ControllerKind::kMpc;
  status_.message = "MPC solved";
  ControlCommand cmd;
  return with_common_torque(cmd, first_u);
}

ControlCommand Controller::compute(const StackConfig& plant, const VecX& state,
                                   const ControlCommand& manual, double time_s) {
  (void)time_s;
  status_.requested = kind_;
  status_.mpc_ok = true;
  if (time_s + 1.0e-12 < last_time_s_) {
    pitch_integral_ = 0.0;
  }
  const double dt_i = std::max(0.0, time_s - last_time_s_);
  last_time_s_ = time_s;
  if (kind_ == ControllerKind::kManual) {
    status_.applied = ControllerKind::kManual;
    status_.message = "manual";
    return manual;
  }
  ControlCommand automatic =
      (kind_ == ControllerKind::kPd) ? pd_command(state) : mpc_command(plant, state, manual);
  if (kind_ == ControllerKind::kPd) {
    status_.applied = ControllerKind::kPd;
    status_.message = "PD";
  }
  // Automatic controllers trim attitude; the caller still supplies settling
  // thrust, transfer rate, and any scripted pulses through `manual`.
  automatic.axial_force_1_n = manual.axial_force_1_n;
  automatic.axial_force_2_n = manual.axial_force_2_n;
  automatic.lateral_force_1_n = manual.lateral_force_1_n;
  automatic.lateral_force_2_n = manual.lateral_force_2_n;
  automatic.transfer_rate_kg_s = manual.transfer_rate_kg_s;
  if (kind_ == ControllerKind::kMpc && status_.applied == ControllerKind::kMpc) {
    pitch_integral_ += stack_pitch_rad(state) * std::max(dt_i, 0.02);
    pitch_integral_ = std::clamp(pitch_integral_, -0.4, 0.4);
    const double trim = std::clamp(-4.0e4 * pitch_integral_, -8.0e3, 8.0e3);
    automatic.torque_1_nm += 0.5 * trim;
    automatic.torque_2_nm += 0.5 * trim;
    if (plant.limit_docked_torque && plant.dock_attached) {
      // Slosh-driven torque loads the dock. While the interface is attached,
      // keep that torque small enough that the lateral load stays below PD.
      automatic.torque_1_nm *= 0.002;
      automatic.torque_2_nm *= 0.002;
    }
  }
  automatic.torque_1_nm += manual.torque_1_nm;
  automatic.torque_2_nm += manual.torque_2_nm;
  return automatic;
}

}  // namespace slosh
