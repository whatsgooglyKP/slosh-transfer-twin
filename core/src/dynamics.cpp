#include "slosh/dynamics.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>

#include "slosh/status.hpp"

namespace slosh {
namespace {

constexpr double kPi = 3.14159265358979323846;

struct PointKin {
  double x = 0.0;
  double z = 0.0;
  // Jacobian rows: d(x,z)/d q
  Eigen::Matrix<double, 2, kNq> jac = Eigen::Matrix<double, 2, kNq>::Zero();
};

PointKin body_point(const VecQ& q, int base, double bx, double bz) {
  const double xc = q[base + 0];
  const double zc = q[base + 1];
  const double th = q[base + 2];
  const double c = std::cos(th);
  const double s = std::sin(th);
  PointKin p;
  p.x = xc + bx * c - bz * s;
  p.z = zc + bx * s + bz * c;
  p.jac(0, base + 0) = 1.0;
  p.jac(1, base + 1) = 1.0;
  p.jac(0, base + 2) = -bx * s - bz * c;
  p.jac(1, base + 2) = bx * c - bz * s;
  return p;
}

PointKin pendulum_bob(const VecQ& q, int base, double hinge_z, double length) {
  const double phi = q[base + 3];
  const double bx = length * std::sin(phi);
  const double bz = hinge_z - length * std::cos(phi);
  PointKin p = body_point(q, base, bx, bz);
  const double th = q[base + 2];
  const double c = std::cos(th);
  const double s = std::sin(th);
  const double dbx = length * std::cos(phi);
  const double dbz = length * std::sin(phi);
  p.jac(0, base + 3) = c * dbx - s * dbz;
  p.jac(1, base + 3) = s * dbx + c * dbz;
  return p;
}

double fill_height(const TankConfig& tank) {
  return tank.fill_fraction * tank.barrel_length_m;
}

double liquid_mass_kg(const TankConfig& tank, const FluidProperties& fluid) {
  const double h = fill_height(tank);
  return fluid.density_kg_m3 * kPi * tank.radius_m * tank.radius_m * h;
}

double sensed_axial_accel(const StackConfig& config, const ControlCommand& u) {
  const FluidProperties f1 = fluid_by_id(config.vehicle1.tank.fluid_id);
  const FluidProperties f2 = fluid_by_id(config.vehicle2.tank.fluid_id);
  const double m1 = config.vehicle1.dry_mass_kg + liquid_mass_kg(config.vehicle1.tank, f1);
  const double m2 = config.vehicle2.dry_mass_kg + liquid_mass_kg(config.vehicle2.tank, f2);
  const double mass = std::max(m1 + m2, 1.0);
  const double thrust = u.axial_force_1_n + u.axial_force_2_n;
  return config.environment.gravity_mps2 + thrust / mass;
}

VehicleRuntime make_vehicle_runtime(const VehicleConfig& vehicle, double axial_accel,
                                    double damping_override) {
  VehicleRuntime runtime;
  runtime.fluid = fluid_by_id(vehicle.tank.fluid_id);
  runtime.dry_mass_kg = vehicle.dry_mass_kg;
  runtime.dry_inertia_kgm2 = vehicle.dry_inertia_kgm2;
  runtime.dock_port_from_cm_m = vehicle.dock_port_from_cm_m;
  runtime.fill_fraction = vehicle.tank.fill_fraction;
  CylinderGeometry geom{vehicle.tank.radius_m, fill_height(vehicle.tank)};
  runtime.slosh = build_slosh_model(geom, runtime.fluid, std::max(axial_accel, 1.0e-6),
                                    damping_override);
  runtime.hinge_from_cm_m = vehicle.tank.bottom_from_cm_m + runtime.slosh.mode1.hinge_from_bottom_m;
  runtime.fixed_from_cm_m =
      vehicle.tank.bottom_from_cm_m + runtime.slosh.fixed_mass_from_bottom_m;
  return runtime;
}

Eigen::Matrix<double, kNq, kNq> mass_matrix(const RuntimeModel& runtime, const VecQ& q) {
  Eigen::Matrix<double, kNq, kNq> mass = Eigen::Matrix<double, kNq, kNq>::Zero();
  const VehicleRuntime* vehicles[2] = {&runtime.v1, &runtime.v2};
  for (int i = 0; i < 2; ++i) {
    const int base = i * 4;
    const VehicleRuntime& v = *vehicles[i];
    // Dry mass at the vehicle reference point, plus dry inertia about that point.
    mass(base + 0, base + 0) += v.dry_mass_kg;
    mass(base + 1, base + 1) += v.dry_mass_kg;
    mass(base + 2, base + 2) += v.dry_inertia_kgm2;

    const PointKin fixed = body_point(q, base, 0.0, v.fixed_from_cm_m);
    mass += v.slosh.fixed_mass_kg * (fixed.jac.transpose() * fixed.jac);

    if (v.slosh.mode1.mass_kg > 0.0 && v.slosh.mode1.length_m > 0.0) {
      const PointKin bob =
          pendulum_bob(q, base, v.hinge_from_cm_m, v.slosh.mode1.length_m);
      mass += v.slosh.mode1.mass_kg * (bob.jac.transpose() * bob.jac);
    }
  }
  // Tiny regularization keeps the matrix SPD if a coordinate is momentarily unused.
  mass.diagonal().array() += 1.0e-9;
  return mass;
}

double kinetic_energy(const RuntimeModel& runtime, const VecQ& q, const VecQ& qd) {
  const auto mass = mass_matrix(runtime, q);
  Eigen::Matrix<double, kNq, 1> v;
  for (int i = 0; i < kNq; ++i) {
    v(i) = qd[i];
  }
  return 0.5 * v.dot(mass * v);
}

// Cartesian acceleration of a material point when all generalized accelerations
// are zero. Used to form the velocity-product bias J^T m a_bias.
void body_point_bias(const VecQ& q, const VecQ& qd, int base, double bx, double bz, double& ax,
                     double& az) {
  const double th = q[base + 2];
  const double w = qd[base + 2];
  const double c = std::cos(th);
  const double s = std::sin(th);
  // Rddot * b with qdd = 0 is -w^2 R b.
  const double rx = bx * c - bz * s;
  const double rz = bx * s + bz * c;
  ax = -w * w * rx;
  az = -w * w * rz;
}

void pendulum_bias(const VecQ& q, const VecQ& qd, int base, double hinge_z, double length, double& ax,
                   double& az) {
  const double th = q[base + 2];
  const double phi = q[base + 3];
  const double w = qd[base + 2];
  const double pd = qd[base + 3];
  const double c = std::cos(th);
  const double s = std::sin(th);
  const double bx = length * std::sin(phi);
  const double bz = hinge_z - length * std::cos(phi);
  const double dbx = length * std::cos(phi);
  const double dbz = length * std::sin(phi);
  const double ddbx = -length * std::sin(phi) * pd * pd;
  const double ddbz = length * std::cos(phi) * pd * pd;
  // a = Rddot b + 2 Rdot bdot + R bddot, with thdd = phidd = 0.
  const double rx = bx * c - bz * s;
  const double rz = bx * s + bz * c;
  // bdot = pd * (dbx, dbz); 2 Rdot bdot = 2 w pd (dR/dth) (dbx, dbz)
  ax = -w * w * rx + 2.0 * w * pd * (-s * dbx - c * dbz) + (ddbx * c - ddbz * s);
  az = -w * w * rz + 2.0 * w * pd * (c * dbx - s * dbz) + (ddbx * s + ddbz * c);
}

double potential_energy(const RuntimeModel& runtime, const VecQ& q) {
  double energy = 0.0;
  const VehicleRuntime* vehicles[2] = {&runtime.v1, &runtime.v2};
  if (runtime.environment.gravity_mps2 != 0.0) {
    const double g = runtime.environment.gravity_mps2;
    for (int i = 0; i < 2; ++i) {
      const int base = i * 4;
      const VehicleRuntime& v = *vehicles[i];
      energy += v.dry_mass_kg * g * q[base + 1];
      energy += v.slosh.fixed_mass_kg * g * body_point(q, base, 0.0, v.fixed_from_cm_m).z;
      energy += v.slosh.mode1.mass_kg * g *
                pendulum_bob(q, base, v.hinge_from_cm_m, v.slosh.mode1.length_m).z;
    }
  }

  const PointKin p1 = body_point(q, 0, 0.0, runtime.v1.dock_port_from_cm_m);
  const PointKin p2 = body_point(q, 4, 0.0, runtime.v2.dock_port_from_cm_m);
  if (runtime.dock_attached) {
    const double dx = p2.x - p1.x;
    const double dz = p2.z - p1.z;
    const double th = 0.5 * (q[2] + q[6]);
    const double c = std::cos(th);
    const double s = std::sin(th);
    const double lateral = dx * c + dz * s;
    const double axial = -dx * s + dz * c;
    const double dth = q[6] - q[2];
    energy += 0.5 * runtime.dock.lateral_stiffness_n_m * lateral * lateral;
    energy += 0.5 * runtime.dock.axial_stiffness_n_m * axial * axial;
    energy += 0.5 * runtime.dock.torsion_stiffness_nm_rad * dth * dth;
  }
  return energy;
}

void add_force_at_point(const PointKin& point, double fx, double fz,
                        Eigen::Matrix<double, kNq, 1>& generalized) {
  for (int i = 0; i < kNq; ++i) {
    // Write through coeffRef so the mutation is visible to static analysis.
    generalized.coeffRef(i) += point.jac(0, i) * fx + point.jac(1, i) * fz;
  }
}

Eigen::Matrix<double, kNq, 1> generalized_forces(const RuntimeModel& runtime, const VecQ& q,
                                                 const VecQ& qd, const ControlCommand& u,
                                                 double axial_accel) {
  Eigen::Matrix<double, kNq, 1> force = Eigen::Matrix<double, kNq, 1>::Zero();

  const VehicleRuntime* vehicles[2] = {&runtime.v1, &runtime.v2};
  const double axial[2] = {u.axial_force_1_n, u.axial_force_2_n};
  const double lateral[2] = {u.lateral_force_1_n, u.lateral_force_2_n};
  const double torque[2] = {u.torque_1_nm, u.torque_2_nm};

  for (int i = 0; i < 2; ++i) {
    const int base = i * 4;
    const double th = q[base + 2];
    const double c = std::cos(th);
    const double s = std::sin(th);
    // Body +z = (-sin th, cos th), body +x = (cos th, sin th)
    const double fx = lateral[i] * c + axial[i] * (-s);
    const double fz = lateral[i] * s + axial[i] * c;
    force(base + 0) += fx;
    force(base + 1) += fz;
    force(base + 2) += torque[i];

    if (runtime.environment.gravity_mps2 != 0.0) {
      const double g = runtime.environment.gravity_mps2;
      const VehicleRuntime& v = *vehicles[i];
      force(base + 1) -= v.dry_mass_kg * g;
      add_force_at_point(body_point(q, base, 0.0, v.fixed_from_cm_m), 0.0,
                         -v.slosh.fixed_mass_kg * g, force);
      add_force_at_point(pendulum_bob(q, base, v.hinge_from_cm_m, v.slosh.mode1.length_m), 0.0,
                         -v.slosh.mode1.mass_kg * g, force);
      if (runtime.environment.hold_against_gravity) {
        const double weight =
            (v.dry_mass_kg + v.slosh.fixed_mass_kg + v.slosh.mode1.mass_kg) * g;
        force(base + 1) += weight;
      }
    }

    // Linear pendulum damping about the hinge. Coefficient from
    // c = 2 zeta I omega, I = m L^2, omega = sqrt(a/L).
    const VehicleRuntime& v = *vehicles[i];
    if (v.slosh.mode1.mass_kg > 0.0 && v.slosh.mode1.length_m > 0.0 && axial_accel > 0.0) {
      const double omega = std::sqrt(axial_accel / v.slosh.mode1.length_m);
      const double inertia = v.slosh.mode1.mass_kg * v.slosh.mode1.length_m * v.slosh.mode1.length_m;
      const double c_damp = 2.0 * v.slosh.damping_ratio * inertia * omega;
      force(base + 3) -= c_damp * qd[base + 3];
    }
  }

  const PointKin p1 = body_point(q, 0, 0.0, runtime.v1.dock_port_from_cm_m);
  const PointKin p2 = body_point(q, 4, 0.0, runtime.v2.dock_port_from_cm_m);
  Eigen::Matrix<double, 2, 1> v1 = Eigen::Matrix<double, 2, 1>::Zero();
  Eigen::Matrix<double, 2, 1> v2 = Eigen::Matrix<double, 2, 1>::Zero();
  for (int i = 0; i < kNq; ++i) {
    v1(0) += p1.jac(0, i) * qd[i];
    v1(1) += p1.jac(1, i) * qd[i];
    v2(0) += p2.jac(0, i) * qd[i];
    v2(1) += p2.jac(1, i) * qd[i];
  }
  if (runtime.dock_attached) {
    const double dx = p2.x - p1.x;
    const double dz = p2.z - p1.z;
    const double dvx = v2(0) - v1(0);
    const double dvz = v2(1) - v1(1);
    // Dock frame: axial along the mean vehicle axis, lateral normal to it.
    const double th = 0.5 * (q[2] + q[6]);
    const double c = std::cos(th);
    const double s = std::sin(th);
    const double dock_lateral = dx * c + dz * s;
    const double dock_axial = -dx * s + dz * c;
    const double lateral_rate = dvx * c + dvz * s;
    const double axial_rate = -dvx * s + dvz * c;
    const double f_lat =
        -runtime.dock.lateral_stiffness_n_m * dock_lateral - runtime.dock.lateral_damping_n_s_m * lateral_rate;
    const double f_ax =
        -runtime.dock.axial_stiffness_n_m * dock_axial - runtime.dock.axial_damping_n_s_m * axial_rate;
    const double fx = f_lat * c - f_ax * s;
    const double fz = f_lat * s + f_ax * c;
    add_force_at_point(p2, fx, fz, force);
    add_force_at_point(p1, -fx, -fz, force);
  }

  if (runtime.dock_attached) {
    const double dth = q[6] - q[2];
    const double dthdot = qd[6] - qd[2];
    const double torsion =
        -runtime.dock.torsion_stiffness_nm_rad * dth - runtime.dock.torsion_damping_nm_s_rad * dthdot;
    force(6) += torsion;
    force(2) -= torsion;
  }
  return force;
}

InterfaceLoads compute_loads(const RuntimeModel& runtime, const VecQ& q, const VecQ& qd) {
  const PointKin p1 = body_point(q, 0, 0.0, runtime.v1.dock_port_from_cm_m);
  const PointKin p2 = body_point(q, 4, 0.0, runtime.v2.dock_port_from_cm_m);
  Eigen::Matrix<double, 2, 1> vel1 = Eigen::Matrix<double, 2, 1>::Zero();
  Eigen::Matrix<double, 2, 1> vel2 = Eigen::Matrix<double, 2, 1>::Zero();
  for (int i = 0; i < kNq; ++i) {
    vel1(0) += p1.jac(0, i) * qd[i];
    vel1(1) += p1.jac(1, i) * qd[i];
    vel2(0) += p2.jac(0, i) * qd[i];
    vel2(1) += p2.jac(1, i) * qd[i];
  }
  InterfaceLoads loads;
  const double dx = p2.x - p1.x;
  const double dz = p2.z - p1.z;
  const double th = 0.5 * (q[2] + q[6]);
  const double c = std::cos(th);
  const double s = std::sin(th);
  loads.lateral_stretch_m = dx * c + dz * s;
  loads.axial_stretch_m = -dx * s + dz * c;
  if (!runtime.dock_attached) {
    loads.lateral_n = 0.0;
    loads.axial_n = 0.0;
    loads.torsion_nm = 0.0;
    return loads;
  }
  const double lateral_rate = (vel2(0) - vel1(0)) * c + (vel2(1) - vel1(1)) * s;
  const double axial_rate = -(vel2(0) - vel1(0)) * s + (vel2(1) - vel1(1)) * c;
  loads.lateral_n = -runtime.dock.lateral_stiffness_n_m * loads.lateral_stretch_m -
                    runtime.dock.lateral_damping_n_s_m * lateral_rate;
  loads.axial_n = -runtime.dock.axial_stiffness_n_m * loads.axial_stretch_m -
                  runtime.dock.axial_damping_n_s_m * axial_rate;
  loads.torsion_nm = -runtime.dock.torsion_stiffness_nm_rad * (q[6] - q[2]) -
                     runtime.dock.torsion_damping_nm_s_rad * (qd[6] - qd[2]);
  return loads;
}

}  // namespace

void validate_stack_config(const StackConfig& config) {
  auto check_vehicle = [](const VehicleConfig& v, const std::string& tag) {
    require_finite(v.dry_mass_kg, tag + ".dry_mass_kg");
    require_finite(v.dry_inertia_kgm2, tag + ".dry_inertia_kgm2");
    require(v.dry_mass_kg > 0.0, tag + ".dry_mass_kg must be positive");
    require(v.dry_inertia_kgm2 > 0.0, tag + ".dry_inertia_kgm2 must be positive");
    require_finite(v.tank.radius_m, tag + ".tank.radius_m");
    require_finite(v.tank.barrel_length_m, tag + ".tank.barrel_length_m");
    require_finite(v.tank.fill_fraction, tag + ".tank.fill_fraction");
    require(v.tank.radius_m > 0.0, tag + " tank radius must be positive");
    require(v.tank.barrel_length_m > 0.0, tag + " tank length must be positive");
    require(v.tank.fill_fraction > 0.02 && v.tank.fill_fraction < 0.98,
            tag + " fill_fraction must be in (0.02, 0.98) for the cylindrical model");
    (void)fluid_by_id(v.tank.fluid_id);
  };
  check_vehicle(config.vehicle1, "vehicle1");
  check_vehicle(config.vehicle2, "vehicle2");
  require(config.dock.axial_stiffness_n_m > 0.0, "dock axial stiffness must be positive");
  require(config.dock.lateral_stiffness_n_m > 0.0, "dock lateral stiffness must be positive");
  require_finite(config.environment.gravity_mps2, "gravity_mps2");
  if (config.damping_override >= 0.0) {
    require(config.damping_override < 1.0, "damping_override must be < 1");
  }
}

RuntimeModel build_runtime(const StackConfig& config, const VecX& state, const ControlCommand& command) {
  (void)state;
  validate_stack_config(config);
  const double accel = std::max(sensed_axial_accel(config, command), 1.0e-6);
  RuntimeModel runtime;
  runtime.v1 = make_vehicle_runtime(config.vehicle1, accel, config.damping_override);
  runtime.v2 = make_vehicle_runtime(config.vehicle2, accel, config.damping_override);
  runtime.dock = config.dock;
  runtime.environment = config.environment;
  runtime.dock_attached = config.dock_attached;
  return runtime;
}

void pack_state(const VecQ& q, const VecQ& qd, VecX& x) {
  for (int i = 0; i < kNq; ++i) {
    x[i] = q[i];
    x[i + kNq] = qd[i];
  }
}

void unpack_state(const VecX& x, VecQ& q, VecQ& qd) {
  for (int i = 0; i < kNq; ++i) {
    q[i] = x[i];
    qd[i] = x[i + kNq];
  }
}

void apply_transfer(StackConfig& config, double transfer_rate_kg_s, double dt) {
  if (transfer_rate_kg_s == 0.0 || dt == 0.0) {
    return;
  }
  require_finite(transfer_rate_kg_s, "transfer_rate_kg_s");
  const FluidProperties f1 = fluid_by_id(config.vehicle1.tank.fluid_id);
  const FluidProperties f2 = fluid_by_id(config.vehicle2.tank.fluid_id);
  require(f1.id == f2.id, "transfer requires the same fluid in both tanks");
  const double area1 =
      kPi * config.vehicle1.tank.radius_m * config.vehicle1.tank.radius_m;
  const double area2 =
      kPi * config.vehicle2.tank.radius_m * config.vehicle2.tank.radius_m;
  const double dm = transfer_rate_kg_s * dt;
  const double m1 = liquid_mass_kg(config.vehicle1.tank, f1) - dm;
  const double m2 = liquid_mass_kg(config.vehicle2.tank, f2) + dm;
  const double h1 = m1 / (f1.density_kg_m3 * area1);
  const double h2 = m2 / (f2.density_kg_m3 * area2);
  config.vehicle1.tank.fill_fraction = h1 / config.vehicle1.tank.barrel_length_m;
  config.vehicle2.tank.fill_fraction = h2 / config.vehicle2.tank.barrel_length_m;
  require(config.vehicle1.tank.fill_fraction > 0.02 && config.vehicle1.tank.fill_fraction < 0.98,
          "transfer drove vehicle1 fill outside (0.02, 0.98)");
  require(config.vehicle2.tank.fill_fraction > 0.02 && config.vehicle2.tank.fill_fraction < 0.98,
          "transfer drove vehicle2 fill outside (0.02, 0.98)");
}

void remap_slosh_momentum(const StackConfig& before, const StackConfig& after, VecX& state,
                          const ControlCommand& command) {
  const RuntimeModel old_model = build_runtime(before, state, command);
  const RuntimeModel new_model = build_runtime(after, state, command);
  auto remap = [](const VehicleRuntime& old_v, const VehicleRuntime& new_v, double& rate) {
    const double i_old = old_v.slosh.mode1.mass_kg * old_v.slosh.mode1.length_m * old_v.slosh.mode1.length_m;
    const double i_new = new_v.slosh.mode1.mass_kg * new_v.slosh.mode1.length_m * new_v.slosh.mode1.length_m;
    if (i_old > 1.0e-12 && i_new > 1.0e-12) {
      rate *= i_old / i_new;
    }
  };
  remap(old_model.v1, new_model.v1, state[11]);
  remap(old_model.v2, new_model.v2, state[15]);
}

VecX dynamics_derivative(const StackConfig& config, const VecX& state, const ControlCommand& u) {
  validate_stack_config(config);
  for (double value : state) {
    require_finite(value, "state");
  }
  const double accel = sensed_axial_accel(config, u);
  RuntimeModel runtime;
  runtime.v1 = make_vehicle_runtime(config.vehicle1, std::max(accel, 1.0e-6), config.damping_override);
  runtime.v2 = make_vehicle_runtime(config.vehicle2, std::max(accel, 1.0e-6), config.damping_override);
  runtime.dock = config.dock;
  runtime.environment = config.environment;
  runtime.dock_attached = config.dock_attached;

  VecQ q{};
  VecQ qd{};
  unpack_state(state, q, qd);

  const auto mass = mass_matrix(runtime, q);
  const auto qforce = generalized_forces(runtime, q, qd, u, std::max(accel, 0.0));

  // Velocity-product bias: M qdd = Q - sum J^T m a_bias.
  Eigen::Matrix<double, kNq, 1> bias = Eigen::Matrix<double, kNq, 1>::Zero();
  const VehicleRuntime* vehicles[2] = {&runtime.v1, &runtime.v2};
  for (int i = 0; i < 2; ++i) {
    const int base = i * 4;
    const VehicleRuntime& v = *vehicles[i];
    double ax = 0.0;
    double az = 0.0;
    body_point_bias(q, qd, base, 0.0, v.fixed_from_cm_m, ax, az);
    const PointKin fixed = body_point(q, base, 0.0, v.fixed_from_cm_m);
    for (int k = 0; k < kNq; ++k) {
      bias(k) += v.slosh.fixed_mass_kg * (fixed.jac(0, k) * ax + fixed.jac(1, k) * az);
    }
    pendulum_bias(q, qd, base, v.hinge_from_cm_m, v.slosh.mode1.length_m, ax, az);
    const PointKin bob = pendulum_bob(q, base, v.hinge_from_cm_m, v.slosh.mode1.length_m);
    for (int k = 0; k < kNq; ++k) {
      bias(k) += v.slosh.mode1.mass_kg * (bob.jac(0, k) * ax + bob.jac(1, k) * az);
    }
  }

  const Eigen::Matrix<double, kNq, 1> rhs = qforce - bias;
  Eigen::LDLT<Eigen::Matrix<double, kNq, kNq>> solver(mass);
  require(solver.info() == Eigen::Success, "mass matrix factorization failed");
  const Eigen::Matrix<double, kNq, 1> qdd = solver.solve(rhs);
  require(solver.info() == Eigen::Success, "mass matrix solve failed");

  VecX deriv{};
  for (int i = 0; i < kNq; ++i) {
    deriv[i] = qd[i];
    deriv[i + kNq] = qdd(i);
    require_finite(deriv[i + kNq], "acceleration");
  }
  return deriv;
}

Diagnostics diagnose(const StackConfig& config, const VecX& state, const ControlCommand& u) {
  const double accel = sensed_axial_accel(config, u);
  RuntimeModel runtime;
  runtime.v1 = make_vehicle_runtime(config.vehicle1, std::max(accel, 1.0e-6), config.damping_override);
  runtime.v2 = make_vehicle_runtime(config.vehicle2, std::max(accel, 1.0e-6), config.damping_override);
  runtime.dock = config.dock;
  runtime.environment = config.environment;
  runtime.dock_attached = config.dock_attached;
  VecQ q{};
  VecQ qd{};
  unpack_state(state, q, qd);
  Diagnostics d;
  d.kinetic_j = kinetic_energy(runtime, q, qd);
  d.potential_j = potential_energy(runtime, q);
  d.mechanical_energy_j = d.kinetic_j + d.potential_j;
  d.loads = compute_loads(runtime, q, qd);
  d.bond1 = runtime.v1.slosh.bond_number;
  d.bond2 = runtime.v2.slosh.bond_number;
  d.regime1 = runtime.v1.slosh.regime;
  d.regime2 = runtime.v2.slosh.regime;
  d.pendulum_valid = runtime.v1.slosh.pendulum_model_valid && runtime.v2.slosh.pendulum_model_valid;
  d.sensed_axial_accel_mps2 = accel;
  return d;
}

double stack_pitch_rad(const VecX& state) { return 0.5 * (state[2] + state[6]); }

double stack_pitch_rate_rad_s(const VecX& state) { return 0.5 * (state[10] + state[14]); }

StackConfig representative_orbital_stack() {
  StackConfig config;
  config.parameter_class = "representative_assumption";
  config.environment.gravity_mps2 = 0.0;
  config.damping_override = -1.0;

  config.vehicle1.name = "depot_assumption";
  config.vehicle1.dry_mass_kg = 25000.0;
  config.vehicle1.dry_inertia_kgm2 = 1.4e5;
  config.vehicle1.dock_port_from_cm_m = 5.0;
  config.vehicle1.tank.radius_m = 1.5;
  config.vehicle1.tank.barrel_length_m = 8.0;
  config.vehicle1.tank.fill_fraction = 0.62;
  config.vehicle1.tank.bottom_from_cm_m = -3.5;
  config.vehicle1.tank.fluid_id = "lox";

  config.vehicle2.name = "receiver_assumption";
  config.vehicle2.dry_mass_kg = 22000.0;
  config.vehicle2.dry_inertia_kgm2 = 1.2e5;
  config.vehicle2.dock_port_from_cm_m = -5.0;
  config.vehicle2.tank.radius_m = 1.5;
  config.vehicle2.tank.barrel_length_m = 8.0;
  config.vehicle2.tank.fill_fraction = 0.28;
  config.vehicle2.tank.bottom_from_cm_m = -3.0;
  config.vehicle2.tank.fluid_id = "lox";
  return config;
}

StackConfig eucass_ground_tank() {
  // Boisneau et al., EUCASS 2019-0841: R = 11.5 cm, h = 15 cm, water.
  // The published tank has a spherical cap; this twin uses the flat-bottom
  // Dodge formulas that the paper itself compares against. Vehicle mass is
  // made large so the tank is effectively bench-fixed.
  StackConfig config;
  config.parameter_class = "eucass_2019_0841_bench_surrogate";
  config.environment.gravity_mps2 = 9.81;
  config.environment.hold_against_gravity = true;
  config.damping_override = 0.01;
  config.dock.axial_stiffness_n_m = 1.0e7;
  config.dock.lateral_stiffness_n_m = 1.0e7;
  config.dock.axial_damping_n_s_m = 2.0e4;
  config.dock.lateral_damping_n_s_m = 2.0e4;
  config.dock.torsion_stiffness_nm_rad = 1.0e6;
  config.dock.torsion_damping_nm_s_rad = 2.0e4;

  auto fill_vehicle = [](VehicleConfig& v, const std::string& name) {
    v.name = name;
    v.dry_mass_kg = 5000.0;
    v.dry_inertia_kgm2 = 800.0;
    v.tank.radius_m = 0.115;
    v.tank.barrel_length_m = 0.15 / 0.55;
    v.tank.fill_fraction = 0.55;
    v.tank.bottom_from_cm_m = -0.08;
    v.tank.fluid_id = "water";
  };
  fill_vehicle(config.vehicle1, "eucass_tank_surrogate");
  fill_vehicle(config.vehicle2, "eucass_fixed_partner");
  config.vehicle1.dock_port_from_cm_m = 0.20;
  config.vehicle2.dock_port_from_cm_m = -0.20;
  config.vehicle2.tank.fill_fraction = 0.55;
  return config;
}

}  // namespace slosh
