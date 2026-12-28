#pragma once

#include <array>
#include <string>
#include <vector>

#include "slosh/fluids.hpp"
#include "slosh/params.hpp"

namespace slosh {

inline constexpr int kNq = 8;
inline constexpr int kNx = 16;

// q = [x1, z1, theta1, phi1, x2, z2, theta2, phi2]
// Planar inertial frame: +z along the docked stack axis at zero pitch, +x lateral.
// theta is pitch; phi is pendulum angle relative to the vehicle, zero when the
// bob hangs toward the tank bottom (-body z) under positive axial acceleration.

struct TankConfig {
  double radius_m = 1.5;
  double barrel_length_m = 6.0;
  double fill_fraction = 0.5;
  double bottom_from_cm_m = -2.0;
  std::string fluid_id = "lox";
};

struct VehicleConfig {
  std::string name = "vehicle";
  double dry_mass_kg = 20000.0;
  double dry_inertia_kgm2 = 80000.0;
  double dock_port_from_cm_m = 4.0;
  TankConfig tank;
};

struct DockConfig {
  double axial_stiffness_n_m = 4.0e5;
  double lateral_stiffness_n_m = 2.5e5;
  double axial_damping_n_s_m = 8.0e3;
  double lateral_damping_n_s_m = 6.0e3;
  double torsion_stiffness_nm_rad = 8.0e4;
  double torsion_damping_nm_s_rad = 6.0e3;
  double axial_load_limit_n = 8.0e4;
  double lateral_load_limit_n = 4.0e4;
};

struct ControlCommand {
  // Body-axis thrusters: +axial along +body z, +lateral along +body x.
  double axial_force_1_n = 0.0;
  double lateral_force_1_n = 0.0;
  double torque_1_nm = 0.0;
  double axial_force_2_n = 0.0;
  double lateral_force_2_n = 0.0;
  double torque_2_nm = 0.0;
  // Positive transfer_rate_kg_s moves liquid from vehicle 1 to vehicle 2.
  double transfer_rate_kg_s = 0.0;
};

struct Environment {
  // Optional uniform field along -z, used only for ground-validation cases.
  double gravity_mps2 = 0.0;
  // Bench support: cancel the stack weight so a ground tank does not free-fall.
  // Without this, gravity and free fall cancel in the vehicle frame and the
  // pendulum correctly sees near-zero effective g.
  bool hold_against_gravity = false;
};

struct StackConfig {
  VehicleConfig vehicle1;
  VehicleConfig vehicle2;
  DockConfig dock;
  Environment environment;
  double damping_override = -1.0;
  bool dock_attached = true;
  // Separation cases keep dock loads small while the interface is still attached.
  bool limit_docked_torque = false;
  // Representative stack is an assumption, not a flight vehicle.
  std::string parameter_class = "representative_assumption";
};

struct VehicleRuntime {
  SloshModel slosh;
  FluidProperties fluid;
  double dry_mass_kg = 0.0;
  double dry_inertia_kgm2 = 0.0;
  double hinge_from_cm_m = 0.0;
  double fixed_from_cm_m = 0.0;
  double dock_port_from_cm_m = 0.0;
  double fill_fraction = 0.0;
};

struct RuntimeModel {
  VehicleRuntime v1;
  VehicleRuntime v2;
  DockConfig dock;
  Environment environment;
  bool dock_attached = true;
};

struct InterfaceLoads {
  double axial_n = 0.0;
  double lateral_n = 0.0;
  double torsion_nm = 0.0;
  double axial_stretch_m = 0.0;
  double lateral_stretch_m = 0.0;
};

struct Diagnostics {
  double kinetic_j = 0.0;
  double potential_j = 0.0;
  double mechanical_energy_j = 0.0;
  InterfaceLoads loads;
  double bond1 = 0.0;
  double bond2 = 0.0;
  std::string regime1;
  std::string regime2;
  bool pendulum_valid = true;
  double sensed_axial_accel_mps2 = 0.0;
};

using VecQ = std::array<double, kNq>;
using VecX = std::array<double, kNx>;

void validate_stack_config(const StackConfig& config);
RuntimeModel build_runtime(const StackConfig& config, const VecX& state, const ControlCommand& command);
void pack_state(const VecQ& q, const VecQ& qd, VecX& x);
void unpack_state(const VecX& x, VecQ& q, VecQ& qd);

// Apply quasi-steady fill update. Mass-flow momentum terms are neglected and
// documented as a limitation.
void apply_transfer(StackConfig& config, double transfer_rate_kg_s, double dt);
// Keep pendulum angle and rescale rate so m L^2 phi_dot is unchanged when
// fill, length, and slosh mass change.
void remap_slosh_momentum(const StackConfig& before, const StackConfig& after, VecX& state,
                          const ControlCommand& command);

VecX dynamics_derivative(const StackConfig& config, const VecX& state, const ControlCommand& u);
Diagnostics diagnose(const StackConfig& config, const VecX& state, const ControlCommand& u);

double stack_pitch_rad(const VecX& state);
double stack_pitch_rate_rad_s(const VecX& state);

StackConfig representative_orbital_stack();
StackConfig eucass_ground_tank();

}  // namespace slosh
