#include "slosh/json_io.hpp"

#include <sstream>

#include "slosh/json.hpp"
#include "slosh/status.hpp"

namespace slosh {
namespace {

std::string escape_json(const std::string& text) {
  std::string out;
  out.push_back('"');
  for (char c : text) {
    if (c == '"' || c == '\\') {
      out.push_back('\\');
    }
    out.push_back(c);
  }
  out.push_back('"');
  return out;
}

}  // namespace

std::string simulation_result_json(const SimResult& result) {
  std::ostringstream os;
  os.setf(std::ios::fmtflags(0), std::ios::floatfield);
  os.precision(8);
  os << "{";
  os << "\"peak_abs_pitch_rad\":" << result.peak_abs_pitch_rad << ",";
  os << "\"rms_pitch_rad\":" << result.rms_pitch_rad << ",";
  os << "\"peak_lateral_load_n\":" << result.peak_lateral_load_n << ",";
  os << "\"peak_axial_load_n\":" << result.peak_axial_load_n << ",";
  os << "\"peak_abs_slosh_rad\":" << result.peak_abs_slosh_rad << ",";
  os << "\"control_effort_nms\":" << result.control_effort_nms << ",";
  os << "\"final_fill1\":" << result.final_fill1 << ",";
  os << "\"final_fill2\":" << result.final_fill2 << ",";
  os << "\"transferred_kg\":" << result.transferred_kg << ",";
  os << "\"any_invalid_regime\":" << (result.any_invalid_regime ? "true" : "false") << ",";
  os << "\"load_limit_exceeded\":" << (result.load_limit_exceeded ? "true" : "false") << ",";
  os << "\"mpc_fallback_count\":" << result.mpc_fallback_count << ",";
  os << "\"final_clearance_m\":" << result.final_clearance_m << ",";
  os << "\"final_separation_rate_mps\":" << result.final_separation_rate_mps << ",";
  os << "\"notes\":" << escape_json(result.notes) << ",";
  os << "\"samples\":[";
  for (size_t i = 0; i < result.samples.size(); ++i) {
    const Sample& s = result.samples[i];
    if (i) {
      os << ",";
    }
    os << "{";
    os << "\"t_s\":" << s.t_s << ",";
    os << "\"pitch_rad\":" << stack_pitch_rad(s.state) << ",";
    os << "\"phi1_rad\":" << s.state[3] << ",";
    os << "\"phi2_rad\":" << s.state[7] << ",";
    os << "\"x1\":" << s.state[0] << ",";
    os << "\"z1\":" << s.state[1] << ",";
    os << "\"theta1\":" << s.state[2] << ",";
    os << "\"x2\":" << s.state[4] << ",";
    os << "\"z2\":" << s.state[5] << ",";
    os << "\"theta2\":" << s.state[6] << ",";
    os << "\"fill1\":" << s.fill1 << ",";
    os << "\"fill2\":" << s.fill2 << ",";
    os << "\"lateral_load_n\":" << s.diagnostics.loads.lateral_n << ",";
    os << "\"axial_load_n\":" << s.diagnostics.loads.axial_n << ",";
    os << "\"bond1\":" << s.diagnostics.bond1 << ",";
    os << "\"accel_mps2\":" << s.diagnostics.sensed_axial_accel_mps2 << ",";
    os << "\"pendulum_valid\":" << (s.diagnostics.pendulum_valid ? "true" : "false") << ",";
    os << "\"regime1\":" << escape_json(s.diagnostics.regime1) << ",";
    os << "\"torque_1_nm\":" << s.command.torque_1_nm << ",";
    os << "\"effort_nms\":" << s.control_effort_nms;
    os << "}";
  }
  os << "]}";
  return os.str();
}

SimRequest request_from_flat_json(const std::string& json) {
  const JsonValue root = JsonValue::parse(json);
  require(root.kind() == JsonValue::Kind::kObject, "simulation request must be a JSON object");
  SimRequest req;
  const std::string plant = root.string_or("plant", "orbital");
  req.stack = plant == "eucass" ? eucass_ground_tank() : representative_orbital_stack();
  req.stack.vehicle1.tank.fill_fraction =
      root.number_or("fill1", req.stack.vehicle1.tank.fill_fraction);
  req.stack.vehicle2.tank.fill_fraction =
      root.number_or("fill2", req.stack.vehicle2.tank.fill_fraction);
  req.stack.damping_override = root.number_or("damping", req.stack.damping_override);
  if (root.has("gravity_mps2")) {
    req.stack.environment.gravity_mps2 = root.at("gravity_mps2").as_number();
  }
  req.duration_s = root.number_or("duration_s", 12.0);
  req.dt_s = root.number_or("dt_s", 0.005);
  req.output_dt_s = root.number_or("output_dt_s", 0.05);
  req.control_dt_s = root.number_or("control_dt_s", 0.02);
  req.controller = controller_kind_from_string(root.string_or("controller", "manual"));
  req.manual.axial_force_1_n = root.number_or("axial_force_n", 0.0);
  req.manual.axial_force_2_n = req.manual.axial_force_1_n;
  req.manual.lateral_force_1_n = root.number_or("lateral_force_n", 0.0);
  req.manual.torque_1_nm = root.number_or("torque_nm", 0.0);
  req.manual.torque_2_nm = req.manual.torque_1_nm;
  req.manual.transfer_rate_kg_s = root.number_or("transfer_rate_kg_s", 0.0);
  req.pulse_force_n = root.number_or("pulse_force_n", 0.0);
  req.pulse_start_s = root.number_or("pulse_start_s", -1.0);
  req.pulse_duration_s = root.number_or("pulse_duration_s", 0.0);
  req.pulse2_force_n = root.number_or("pulse2_force_n", 0.0);
  req.pulse2_start_s = root.number_or("pulse2_start_s", -1.0);
  req.pulse2_duration_s = root.number_or("pulse2_duration_s", 0.0);
  req.disturbance_torque_nm = root.number_or("disturbance_torque_nm", 0.0);
  req.disturbance_start_s = root.number_or("disturbance_start_s", -1.0);
  req.disturbance_duration_s = root.number_or("disturbance_duration_s", 0.0);
  req.seed = static_cast<unsigned>(root.number_or("seed", 1.0));
  req.undock_time_s = root.number_or("undock_time_s", -1.0);
  req.stack.limit_docked_torque = req.undock_time_s >= 0.0;
  req.separation_force_n = root.number_or("separation_force_n", 0.0);
  req.separation_duration_s = root.number_or("separation_duration_s", 0.4);
  req.initial_state = default_initial_state(req.stack);
  req.initial_state[2] = root.number_or("theta0", 0.0);
  req.initial_state[6] = req.initial_state[2];
  req.initial_state[3] = root.number_or("phi1_0", 0.0);
  req.initial_state[7] = root.number_or("phi2_0", 0.0);
  req.initial_state[10] = root.number_or("omega0", 0.0);
  req.initial_state[14] = req.initial_state[10];
  return req;
}

}  // namespace slosh
