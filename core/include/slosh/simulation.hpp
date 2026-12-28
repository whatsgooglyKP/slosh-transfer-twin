#pragma once

#include <string>
#include <vector>

#include "slosh/control.hpp"

namespace slosh {

struct Sample {
  double t_s = 0.0;
  VecX state{};
  ControlCommand command{};
  Diagnostics diagnostics{};
  double fill1 = 0.0;
  double fill2 = 0.0;
  double control_effort_nms = 0.0;
};

struct SimRequest {
  StackConfig stack;
  VecX initial_state{};
  double duration_s = 20.0;
  double dt_s = 0.005;
  double output_dt_s = 0.05;
  double control_dt_s = 0.02;
  ControllerKind controller = ControllerKind::kManual;
  PdGains pd{};
  MpcConfig mpc{};
  // Piecewise-constant manual command used when controller == manual, and as
  // the open-loop base command that automatic controllers add torques onto.
  ControlCommand manual{};
  // Optional pulse train on vehicle-1 lateral force, for timed-pulse scenarios.
  double pulse_force_n = 0.0;
  double pulse_start_s = -1.0;
  double pulse_duration_s = 0.0;
  double pulse2_force_n = 0.0;
  double pulse2_start_s = -1.0;
  double pulse2_duration_s = 0.0;
  double disturbance_torque_nm = 0.0;
  double disturbance_start_s = -1.0;
  double disturbance_duration_s = 0.0;
  unsigned seed = 1;
  // If >= 0, release the dock at this time and apply a separation force pair.
  double undock_time_s = -1.0;
  double separation_force_n = 0.0;
  double separation_duration_s = 0.4;
};

struct SimResult {
  std::vector<Sample> samples;
  double peak_abs_pitch_rad = 0.0;
  double rms_pitch_rad = 0.0;
  double peak_lateral_load_n = 0.0;
  double peak_axial_load_n = 0.0;
  double peak_abs_slosh_rad = 0.0;
  double control_effort_nms = 0.0;
  double final_fill1 = 0.0;
  double final_fill2 = 0.0;
  double transferred_kg = 0.0;
  bool any_invalid_regime = false;
  bool load_limit_exceeded = false;
  int mpc_fallback_count = 0;
  double final_clearance_m = 0.0;
  double final_separation_rate_mps = 0.0;
  std::string notes;
};

void validate_sim_request(const SimRequest& request);
SimResult run_simulation(const SimRequest& request);
VecX default_initial_state(const StackConfig& stack);

}  // namespace slosh
