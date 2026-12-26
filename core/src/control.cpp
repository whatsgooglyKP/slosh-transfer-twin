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

bool solve_box_qp(const Eigen::MatrixXd& hessian, const Eigen::VectorXd& gradient, double limit,
                  int max_iterations, Eigen::VectorXd& solution) {
  const int n = static_cast<int>(gradient.size());
  Eigen::LDLT<Eigen::MatrixXd> ldlt(hessian);
  if (ldlt.info() != Eigen::Success) {
    return false;
  }
  solution = ldlt.solve(-gradient);
  if (ldlt.info() != Eigen::Success || !solution.allFinite()) {
    return false;
  }
  bool feasible = true;
  for (int i = 0; i < n; ++i) {
    if (std::abs(solution(i)) > limit) {
      feasible = false;
      break;
    }
  }
  if (feasible) {
    return true;
  }

  // Deterministic projected gradient fallback when the unconstrained minimizer
  // violates the torque box. Failure here triggers the PD safe fallback.
  solution.setZero();
  const double lipschitz = std::max(hessian.cwiseAbs().rowwise().sum().maxCoeff(), 1.0e-9);
  const double step = 1.0 / lipschitz;
  for (int iter = 0; iter < max_iterations; ++iter) {
    const Eigen::VectorXd grad = hessian * solution + gradient;
    solution -= step * grad;
    for (int i = 0; i < n; ++i) {
      solution(i) = std::clamp(solution(i), -limit, limit);
    }
  }
  return solution.allFinite();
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

Controller::Controller(ControllerKind kind, PdGains pd, MpcConfig mpc)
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
  Eigen::Matrix<double, kRed, 1> b = Eigen::Matrix<double, kRed, 1>::Zero();
  constexpr double kEps = 1.0e-5;
  // Linearize about the commanded settling thrust. Using a zero command would
  // drop orbital effective gravity to ~0 and freeze the pendulum model.
  ControlCommand trim = manual;
  trim.torque_1_nm = 0.0;
  trim.torque_2_nm = 0.0;
  const VecX f0 = dynamics_derivative(plant, state, trim);
  const auto r0 = reduced_state(f0);
  for (int j = 0; j < kRed; ++j) {
    Eigen::Matrix<double, kRed, 1> delta = Eigen::Matrix<double, kRed, 1>::Zero();
    delta(j) = kEps;
    const VecX fp = dynamics_derivative(plant, apply_reduced_perturbation(state, delta), trim);
    const VecX fm = dynamics_derivative(plant, apply_reduced_perturbation(state, -delta), trim);
    a.col(j) = (reduced_state(fp) - reduced_state(fm)) / (2.0 * kEps);
  }
  ControlCommand plus = with_common_torque(trim, kEps);
  ControlCommand minus = with_common_torque(trim, -kEps);
  const VecX fp = dynamics_derivative(plant, state, plus);
  const VecX fm = dynamics_derivative(plant, state, minus);
  b = (reduced_state(fp) - reduced_state(fm)) / (2.0 * kEps);
  (void)r0;

  const Eigen::Matrix<double, kRed, kRed> ad =
      Eigen::Matrix<double, kRed, kRed>::Identity() + dt * a;
  const Eigen::Matrix<double, kRed, 1> bd = dt * b;

  Eigen::Matrix<double, kRed, kRed> q = Eigen::Matrix<double, kRed, kRed>::Zero();
  q(0, 0) = mpc_.q_pitch;
  q(1, 1) = mpc_.q_rate;
  q(2, 2) = mpc_.q_slosh;
  q(3, 3) = mpc_.q_slosh_rate;
  q(4, 4) = mpc_.q_slosh;
  q(5, 5) = mpc_.q_slosh_rate;

  // Condensed prediction: X = Sx x0 + Su U
  Eigen::MatrixXd sx(kRed * n, kRed);
  Eigen::MatrixXd su = Eigen::MatrixXd::Zero(kRed * n, n);
  Eigen::Matrix<double, kRed, kRed> a_pow = Eigen::Matrix<double, kRed, kRed>::Identity();
  for (int i = 0; i < n; ++i) {
    a_pow = ad * a_pow;
    sx.block(i * kRed, 0, kRed, kRed) = a_pow;
    Eigen::Matrix<double, kRed, 1> col = bd;
    for (int k = i; k >= 0; --k) {
      su.block(kRed * i, k, kRed, 1) = col;
      col = ad * col;
    }
  }

  Eigen::MatrixXd qbar = Eigen::MatrixXd::Zero(kRed * n, kRed * n);
  for (int i = 0; i < n; ++i) {
    qbar.block(i * kRed, i * kRed, kRed, kRed) = q;
  }
  const Eigen::MatrixXd hessian = su.transpose() * qbar * su +
                                  mpc_.r_torque * Eigen::MatrixXd::Identity(n, n);
  const Eigen::VectorXd gradient = su.transpose() * qbar * sx * x0;

  Eigen::VectorXd u_seq;
  if (!solve_box_qp(hessian, gradient, mpc_.torque_limit_nm, mpc_.max_iterations, u_seq)) {
    status_.mpc_ok = false;
    status_.applied = ControllerKind::kPd;
    status_.message = "MPC solver failed; fell back to PD";
    return pd_command(state);
  }
  status_.mpc_ok = true;
  status_.applied = ControllerKind::kMpc;
  status_.message = "MPC solved";
  ControlCommand cmd;
  return with_common_torque(cmd, u_seq(0));
}

ControlCommand Controller::compute(const StackConfig& plant, const VecX& state,
                                   const ControlCommand& manual, double time_s) {
  (void)time_s;
  status_.requested = kind_;
  status_.mpc_ok = true;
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
  automatic.torque_1_nm += manual.torque_1_nm;
  automatic.torque_2_nm += manual.torque_2_nm;
  return automatic;
}

}  // namespace slosh
