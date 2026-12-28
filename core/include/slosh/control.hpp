#pragma once

#include <string>

#include "slosh/dynamics.hpp"

namespace slosh {

enum class ControllerKind { kManual, kPd, kMpc };

struct PdGains {
  double kp_nm_rad = 2.5e5;
  double kd_nm_s_rad = 1.2e5;
  double torque_limit_nm = 4.0e4;
};

struct MpcConfig {
  int horizon = 25;
  double dt_s = 0.02;
  double q_pitch = 6.0e5;
  double q_rate = 8.0e4;
  double q_slosh = 4.0e5;
  double q_slosh_rate = 5.0e4;
  double r_torque = 2.4e-6;
  double torque_limit_nm = 4.0e4;
  int max_iterations = 60;
};

struct ControlStatus {
  ControllerKind requested = ControllerKind::kManual;
  ControllerKind applied = ControllerKind::kManual;
  bool mpc_ok = true;
  std::string message;
};

class Controller {
 public:
  explicit Controller(ControllerKind kind, const PdGains& pd = {}, const MpcConfig& mpc = {});

  ControlCommand compute(const StackConfig& plant, const VecX& state, const ControlCommand& manual,
                         double time_s);
  const ControlStatus& status() const { return status_; }
  void set_kind(ControllerKind kind) { kind_ = kind; }
  ControllerKind kind() const { return kind_; }

 private:
  ControlCommand pd_command(const VecX& state) const;
  ControlCommand mpc_command(const StackConfig& plant, const VecX& state, const ControlCommand& manual);

  ControllerKind kind_;
  PdGains pd_;
  MpcConfig mpc_;
  ControlStatus status_;
  double pitch_integral_ = 0.0;
  double last_time_s_ = 0.0;
};

ControllerKind controller_kind_from_string(const std::string& name);

}  // namespace slosh
