#include "slosh/simulation.hpp"

#include <algorithm>
#include <cmath>

#include "slosh/integrator.hpp"
#include "slosh/status.hpp"

namespace slosh {
namespace {

bool in_window(double t, double start, double duration) {
  return start >= 0.0 && duration > 0.0 && t >= start && t < start + duration;
}

ControlCommand command_at(const SimRequest& request, const ControlCommand& base, double t) {
  ControlCommand u = base;
  if (in_window(t, request.pulse_start_s, request.pulse_duration_s)) {
    u.lateral_force_1_n += request.pulse_force_n;
  }
  if (in_window(t, request.pulse2_start_s, request.pulse2_duration_s)) {
    u.lateral_force_1_n += request.pulse2_force_n;
  }
  if (in_window(t, request.disturbance_start_s, request.disturbance_duration_s)) {
    u.torque_1_nm += request.disturbance_torque_nm;
  }
  return u;
}

Sample make_sample(const StackConfig& stack, const VecX& state, const ControlCommand& u, double t,
                   double effort) {
  Sample sample;
  sample.t_s = t;
  sample.state = state;
  sample.command = u;
  sample.diagnostics = diagnose(stack, state, u);
  sample.fill1 = stack.vehicle1.tank.fill_fraction;
  sample.fill2 = stack.vehicle2.tank.fill_fraction;
  sample.control_effort_nms = effort;
  return sample;
}

}  // namespace

void validate_sim_request(const SimRequest& request) {
  validate_stack_config(request.stack);
  require_finite(request.duration_s, "duration_s");
  require_finite(request.dt_s, "dt_s");
  require_finite(request.output_dt_s, "output_dt_s");
  require(request.duration_s > 0.0 && request.duration_s <= 180.0, "duration_s must be in (0, 180]");
  require(request.dt_s > 0.0 && request.dt_s <= 0.02, "dt_s must be in (0, 0.02]");
  require(request.output_dt_s >= request.dt_s, "output_dt_s must be >= dt_s");
  require(request.control_dt_s >= request.dt_s, "control_dt_s must be >= dt_s");
  for (double value : request.initial_state) {
    require_finite(value, "initial_state");
  }
}

VecX default_initial_state(const StackConfig& stack) {
  validate_stack_config(stack);
  VecX x{};
  // Place vehicle 2 so the docking ports coincide at the origin stack.
  x[0] = 0.0;
  x[1] = 0.0;
  x[4] = 0.0;
  x[5] = stack.vehicle1.dock_port_from_cm_m - stack.vehicle2.dock_port_from_cm_m;
  return x;
}

SimResult run_simulation(const SimRequest& request) {
  validate_sim_request(request);
  StackConfig stack = request.stack;
  VecX state = request.initial_state;
  Controller controller(request.controller, request.pd, request.mpc);

  SimResult result;
  double t = 0.0;
  double next_output = 0.0;
  double effort = 0.0;
  double pitch_sq = 0.0;
  int pitch_n = 0;
  const double fill1_0 = stack.vehicle1.tank.fill_fraction;
  (void)fill1_0;

  ControlCommand last_u = request.manual;
  ControlCommand held_u = request.manual;
  double next_control = 0.0;
  result.samples.push_back(make_sample(stack, state, last_u, t, effort));
  next_output += request.output_dt_s;

  const int max_steps = static_cast<int>(std::ceil(request.duration_s / request.dt_s)) + 2;
  for (int step = 0; step < max_steps && t < request.duration_s - 0.5 * request.dt_s; ++step) {
    if (request.undock_time_s >= 0.0 && t + 1.0e-12 >= request.undock_time_s) {
      stack.dock_attached = false;
    }
    ControlCommand manual = command_at(request, request.manual, t);
    if (!stack.dock_attached && request.separation_force_n != 0.0 &&
        t < request.undock_time_s + request.separation_duration_s) {
      // Equal settling thrust stays on so the pendulum keeps a restoring axis.
      // The differential force opens the gap after the dock is released.
      manual.axial_force_1_n -= request.separation_force_n;
      manual.axial_force_2_n += request.separation_force_n;
      manual.lateral_force_1_n += 0.25 * request.separation_force_n;
    }
    if (t + 1.0e-12 >= next_control) {
      held_u = controller.compute(stack, state, manual, t);
      if (controller.status().requested == ControllerKind::kMpc && !controller.status().mpc_ok) {
        result.mpc_fallback_count += 1;
      }
      next_control += request.control_dt_s;
    } else {
      // Hold the automatic torque, but keep scripted pulses and thrust current.
      held_u.axial_force_1_n = manual.axial_force_1_n;
      held_u.axial_force_2_n = manual.axial_force_2_n;
      held_u.lateral_force_1_n = manual.lateral_force_1_n;
      held_u.lateral_force_2_n = manual.lateral_force_2_n;
      held_u.transfer_rate_kg_s = manual.transfer_rate_kg_s;
    }
    ControlCommand u = held_u;
    last_u = u;
    state = rk4_step(stack, state, u, request.dt_s);
    if (u.transfer_rate_kg_s != 0.0) {
      const StackConfig before = stack;
      apply_transfer(stack, u.transfer_rate_kg_s, request.dt_s);
      remap_slosh_momentum(before, stack, state, u);
    }
    t += request.dt_s;
    effort += (std::abs(u.torque_1_nm) + std::abs(u.torque_2_nm)) * request.dt_s;

    const double pitch = stack_pitch_rad(state);
    result.peak_abs_pitch_rad = std::max(result.peak_abs_pitch_rad, std::abs(pitch));
    pitch_sq += pitch * pitch;
    pitch_n += 1;
    result.peak_abs_slosh_rad =
        std::max(result.peak_abs_slosh_rad, std::max(std::abs(state[3]), std::abs(state[7])));

    const Diagnostics d = diagnose(stack, state, u);
    result.peak_lateral_load_n = std::max(result.peak_lateral_load_n, std::abs(d.loads.lateral_n));
    result.peak_axial_load_n = std::max(result.peak_axial_load_n, std::abs(d.loads.axial_n));
    if (!d.pendulum_valid) {
      result.any_invalid_regime = true;
    }
    if (std::abs(d.loads.lateral_n) > stack.dock.lateral_load_limit_n ||
        std::abs(d.loads.axial_n) > stack.dock.axial_load_limit_n) {
      result.load_limit_exceeded = true;
    }

    if (t + 1.0e-12 >= next_output) {
      result.samples.push_back(make_sample(stack, state, u, t, effort));
      next_output += request.output_dt_s;
    }
  }

  if (result.samples.empty() || result.samples.back().t_s < t - 1.0e-9) {
    result.samples.push_back(make_sample(stack, state, last_u, t, effort));
  }
  result.rms_pitch_rad = pitch_n > 0 ? std::sqrt(pitch_sq / pitch_n) : 0.0;
  result.control_effort_nms = effort;
  result.final_fill1 = stack.vehicle1.tank.fill_fraction;
  result.final_fill2 = stack.vehicle2.tank.fill_fraction;
  const FluidProperties fluid = fluid_by_id(stack.vehicle1.tank.fluid_id);
  const double area = 3.14159265358979323846 * request.stack.vehicle1.tank.radius_m *
                      request.stack.vehicle1.tank.radius_m;
  const double m0 = fluid.density_kg_m3 * area * request.stack.vehicle1.tank.fill_fraction *
                    request.stack.vehicle1.tank.barrel_length_m;
  const double m1 = fluid.density_kg_m3 * area * stack.vehicle1.tank.fill_fraction *
                    stack.vehicle1.tank.barrel_length_m;
  result.transferred_kg = m0 - m1;
  {
    const Diagnostics end = diagnose(stack, state, last_u);
    result.final_clearance_m = std::hypot(end.loads.lateral_stretch_m, end.loads.axial_stretch_m);
    result.final_separation_rate_mps = end.loads.axial_stretch_m >= 0.0 ? std::abs(state[13] - state[5])
                                                                      : -(std::abs(state[13] - state[5]));
  }
  result.notes =
      "Quasi-steady fill update; mass-flow momentum terms neglected. "
      "Pendulum model flagged invalid when Bond number < 10. "
      "Not flight-qualified.";
  return result;
}

}  // namespace slosh
