#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "slosh/control.hpp"
#include "slosh/dynamics.hpp"
#include "slosh/params.hpp"
#include "slosh/simulation.hpp"

namespace py = pybind11;

namespace {

py::dict sample_to_dict(const slosh::Sample& sample) {
  py::dict d;
  d["t_s"] = sample.t_s;
  d["state"] = sample.state;
  d["fill1"] = sample.fill1;
  d["fill2"] = sample.fill2;
  d["pitch_rad"] = slosh::stack_pitch_rad(sample.state);
  d["phi1_rad"] = sample.state[3];
  d["phi2_rad"] = sample.state[7];
  d["lateral_load_n"] = sample.diagnostics.loads.lateral_n;
  d["axial_load_n"] = sample.diagnostics.loads.axial_n;
  d["bond1"] = sample.diagnostics.bond1;
  d["bond2"] = sample.diagnostics.bond2;
  d["regime1"] = sample.diagnostics.regime1;
  d["regime2"] = sample.diagnostics.regime2;
  d["pendulum_valid"] = sample.diagnostics.pendulum_valid;
  d["accel_mps2"] = sample.diagnostics.sensed_axial_accel_mps2;
  d["torque_1_nm"] = sample.command.torque_1_nm;
  d["torque_2_nm"] = sample.command.torque_2_nm;
  d["effort_nms"] = sample.control_effort_nms;
  d["x1"] = sample.state[0];
  d["z1"] = sample.state[1];
  d["theta1"] = sample.state[2];
  d["x2"] = sample.state[4];
  d["z2"] = sample.state[5];
  d["theta2"] = sample.state[6];
  return d;
}

}  // namespace

PYBIND11_MODULE(slosh_py, m) {
  m.doc() = "Slosh-aware propellant-transfer twin (not flight-qualified)";

  py::class_<slosh::FluidProperties>(m, "FluidProperties")
      .def_readonly("id", &slosh::FluidProperties::id)
      .def_readonly("name", &slosh::FluidProperties::name)
      .def_readonly("temperature_k", &slosh::FluidProperties::temperature_k)
      .def_readonly("density_kg_m3", &slosh::FluidProperties::density_kg_m3)
      .def_readonly("surface_tension_n_m", &slosh::FluidProperties::surface_tension_n_m)
      .def_readonly("source", &slosh::FluidProperties::source);

  py::class_<slosh::TankConfig>(m, "TankConfig")
      .def(py::init<>())
      .def_readwrite("radius_m", &slosh::TankConfig::radius_m)
      .def_readwrite("barrel_length_m", &slosh::TankConfig::barrel_length_m)
      .def_readwrite("fill_fraction", &slosh::TankConfig::fill_fraction)
      .def_readwrite("bottom_from_cm_m", &slosh::TankConfig::bottom_from_cm_m)
      .def_readwrite("fluid_id", &slosh::TankConfig::fluid_id);

  py::class_<slosh::VehicleConfig>(m, "VehicleConfig")
      .def(py::init<>())
      .def_readwrite("name", &slosh::VehicleConfig::name)
      .def_readwrite("dry_mass_kg", &slosh::VehicleConfig::dry_mass_kg)
      .def_readwrite("dry_inertia_kgm2", &slosh::VehicleConfig::dry_inertia_kgm2)
      .def_readwrite("dock_port_from_cm_m", &slosh::VehicleConfig::dock_port_from_cm_m)
      .def_readwrite("tank", &slosh::VehicleConfig::tank);

  py::class_<slosh::DockConfig>(m, "DockConfig")
      .def(py::init<>())
      .def_readwrite("axial_stiffness_n_m", &slosh::DockConfig::axial_stiffness_n_m)
      .def_readwrite("lateral_stiffness_n_m", &slosh::DockConfig::lateral_stiffness_n_m)
      .def_readwrite("axial_damping_n_s_m", &slosh::DockConfig::axial_damping_n_s_m)
      .def_readwrite("lateral_damping_n_s_m", &slosh::DockConfig::lateral_damping_n_s_m)
      .def_readwrite("torsion_stiffness_nm_rad", &slosh::DockConfig::torsion_stiffness_nm_rad)
      .def_readwrite("torsion_damping_nm_s_rad", &slosh::DockConfig::torsion_damping_nm_s_rad)
      .def_readwrite("axial_load_limit_n", &slosh::DockConfig::axial_load_limit_n)
      .def_readwrite("lateral_load_limit_n", &slosh::DockConfig::lateral_load_limit_n);

  py::class_<slosh::StackConfig>(m, "StackConfig")
      .def(py::init<>())
      .def_readwrite("vehicle1", &slosh::StackConfig::vehicle1)
      .def_readwrite("vehicle2", &slosh::StackConfig::vehicle2)
      .def_readwrite("dock", &slosh::StackConfig::dock)
      .def_readwrite("damping_override", &slosh::StackConfig::damping_override)
      .def_readwrite("parameter_class", &slosh::StackConfig::parameter_class)
      .def_property(
          "gravity_mps2",
          [](const slosh::StackConfig& c) { return c.environment.gravity_mps2; },
          [](slosh::StackConfig& c, double g) { c.environment.gravity_mps2 = g; })
      .def_property(
          "hold_against_gravity",
          [](const slosh::StackConfig& c) { return c.environment.hold_against_gravity; },
          [](slosh::StackConfig& c, bool hold) { c.environment.hold_against_gravity = hold; });

  py::class_<slosh::ControlCommand>(m, "ControlCommand")
      .def(py::init<>())
      .def_readwrite("axial_force_1_n", &slosh::ControlCommand::axial_force_1_n)
      .def_readwrite("lateral_force_1_n", &slosh::ControlCommand::lateral_force_1_n)
      .def_readwrite("torque_1_nm", &slosh::ControlCommand::torque_1_nm)
      .def_readwrite("axial_force_2_n", &slosh::ControlCommand::axial_force_2_n)
      .def_readwrite("lateral_force_2_n", &slosh::ControlCommand::lateral_force_2_n)
      .def_readwrite("torque_2_nm", &slosh::ControlCommand::torque_2_nm)
      .def_readwrite("transfer_rate_kg_s", &slosh::ControlCommand::transfer_rate_kg_s);

  py::class_<slosh::SimRequest>(m, "SimRequest")
      .def(py::init<>())
      .def_readwrite("stack", &slosh::SimRequest::stack)
      .def_readwrite("duration_s", &slosh::SimRequest::duration_s)
      .def_readwrite("dt_s", &slosh::SimRequest::dt_s)
      .def_readwrite("output_dt_s", &slosh::SimRequest::output_dt_s)
      .def_readwrite("manual", &slosh::SimRequest::manual)
      .def_readwrite("pulse_force_n", &slosh::SimRequest::pulse_force_n)
      .def_readwrite("pulse_start_s", &slosh::SimRequest::pulse_start_s)
      .def_readwrite("pulse_duration_s", &slosh::SimRequest::pulse_duration_s)
      .def_readwrite("pulse2_force_n", &slosh::SimRequest::pulse2_force_n)
      .def_readwrite("pulse2_start_s", &slosh::SimRequest::pulse2_start_s)
      .def_readwrite("pulse2_duration_s", &slosh::SimRequest::pulse2_duration_s)
      .def_readwrite("disturbance_torque_nm", &slosh::SimRequest::disturbance_torque_nm)
      .def_readwrite("disturbance_start_s", &slosh::SimRequest::disturbance_start_s)
      .def_readwrite("disturbance_duration_s", &slosh::SimRequest::disturbance_duration_s)
      .def_readwrite("seed", &slosh::SimRequest::seed)
      .def_property(
          "controller",
          [](const slosh::SimRequest& r) {
            if (r.controller == slosh::ControllerKind::kPd) return "pd";
            if (r.controller == slosh::ControllerKind::kMpc) return "mpc";
            return "manual";
          },
          [](slosh::SimRequest& r, const std::string& name) {
            r.controller = slosh::controller_kind_from_string(name);
          })
      .def_property(
          "initial_state",
          [](const slosh::SimRequest& r) { return r.initial_state; },
          [](slosh::SimRequest& r, const std::array<double, slosh::kNx>& x) { r.initial_state = x; });

  m.def("representative_orbital_stack", &slosh::representative_orbital_stack);
  m.def("eucass_ground_tank", &slosh::eucass_ground_tank);
  m.def("default_initial_state", &slosh::default_initial_state);
  m.def("fluid_by_id", &slosh::fluid_by_id);
  m.def("bond_regime", &slosh::bond_regime);
  m.def("cylindrical_frequency_hz", [](double radius_m, double fill_height_m, double accel) {
    slosh::CylinderGeometry geom{radius_m, fill_height_m};
    return slosh::cylindrical_pendulum_mode(geom, 1.0, accel, 1).natural_frequency_hz;
  });
  m.def("run_simulation", [](const slosh::SimRequest& request) {
    const slosh::SimResult result = slosh::run_simulation(request);
    py::dict out;
    py::list samples;
    for (const auto& sample : result.samples) {
      samples.append(sample_to_dict(sample));
    }
    out["samples"] = samples;
    out["peak_abs_pitch_rad"] = result.peak_abs_pitch_rad;
    out["rms_pitch_rad"] = result.rms_pitch_rad;
    out["peak_lateral_load_n"] = result.peak_lateral_load_n;
    out["peak_axial_load_n"] = result.peak_axial_load_n;
    out["peak_abs_slosh_rad"] = result.peak_abs_slosh_rad;
    out["control_effort_nms"] = result.control_effort_nms;
    out["final_fill1"] = result.final_fill1;
    out["final_fill2"] = result.final_fill2;
    out["transferred_kg"] = result.transferred_kg;
    out["any_invalid_regime"] = result.any_invalid_regime;
    out["load_limit_exceeded"] = result.load_limit_exceeded;
    out["mpc_fallback_count"] = result.mpc_fallback_count;
    out["notes"] = result.notes;
    return out;
  });
}
