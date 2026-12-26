#include "slosh/params.hpp"

#include <algorithm>
#include <cmath>

#include "slosh/status.hpp"

namespace slosh {
namespace {

constexpr double kPi = 3.14159265358979323846;

void validate_geometry(const CylinderGeometry& geom) {
  require_finite(geom.radius_m, "radius_m");
  require_finite(geom.fill_height_m, "fill_height_m");
  require(geom.radius_m > 0.0, "radius_m must be positive");
  require(geom.fill_height_m > 0.0, "fill_height_m must be positive");
}

}  // namespace

double bessel_j1_prime_root(int mode_index_1based) {
  require(mode_index_1based >= 1 && mode_index_1based <= 3,
          "only modes 1..3 are tabulated");
  // Dodge (2000) Table 3.2: xi1 = 1.841; xi2 = 5.329; xi3 = 8.531.
  constexpr double kRoots[3] = {1.841, 5.329, 8.531};
  return kRoots[mode_index_1based - 1];
}

PendulumMode cylindrical_pendulum_mode(const CylinderGeometry& geom,
                                       double liquid_mass_kg,
                                       double axial_accel_mps2,
                                       int mode_index_1based) {
  validate_geometry(geom);
  require_finite(liquid_mass_kg, "liquid_mass_kg");
  require_finite(axial_accel_mps2, "axial_accel_mps2");
  require(liquid_mass_kg > 0.0, "liquid_mass_kg must be positive");

  const double d = 2.0 * geom.radius_m;
  const double h = geom.fill_height_m;
  const double xi = bessel_j1_prime_root(mode_index_1based);
  const double two_xi_h_over_d = 2.0 * xi * h / d;
  const double tanh_term = std::tanh(two_xi_h_over_d);
  require(tanh_term > 0.0, "degenerate fill for pendulum length");

  PendulumMode mode;
  mode.mode = mode_index_1based;
  mode.xi = xi;
  // Ln = d / (2 xi tanh(2 xi h / d))
  mode.length_m = d / (2.0 * xi * tanh_term);
  // mn = m_liq * d * tanh(2 xi h / d) / (xi * (xi^2 - 1) * h)
  mode.mass_kg = liquid_mass_kg * d * tanh_term / (xi * (xi * xi - 1.0) * h);

  // Dodge (2000) hinge location measured from the tank mid-depth, reproduced
  // by EUCASS 2019-0841 for the 2000 edition:
  //   l_surface = -(d / (2 xi)) * (tanh(xi h / d) - 1/sinh(2 xi h / d))
  // which matches the tabulated -4.1 cm for the EUCASS bench case.
  const double xi_h_over_d = xi * h / d;
  const double hinge_from_surface =
      -(d / (2.0 * xi)) *
      (std::tanh(xi_h_over_d) - 1.0 / std::sinh(2.0 * xi_h_over_d));
  mode.hinge_from_bottom_m = h + hinge_from_surface;

  if (axial_accel_mps2 > 0.0) {
    const double omega = std::sqrt(axial_accel_mps2 / mode.length_m);
    mode.natural_frequency_hz = omega / (2.0 * kPi);
  } else {
    mode.natural_frequency_hz = 0.0;
  }
  return mode;
}

double mikishev_damping_ratio(double kinematic_viscosity_m2_s,
                              double axial_accel_mps2,
                              double radius_m,
                              double fill_height_m) {
  require_finite(kinematic_viscosity_m2_s, "kinematic_viscosity_m2_s");
  require_finite(axial_accel_mps2, "axial_accel_mps2");
  require_finite(radius_m, "radius_m");
  require_finite(fill_height_m, "fill_height_m");
  require(kinematic_viscosity_m2_s > 0.0, "kinematic viscosity must be positive");
  require(radius_m > 0.0, "radius_m must be positive");
  require(fill_height_m > 0.0, "fill_height_m must be positive");
  if (axial_accel_mps2 <= 0.0) {
    return 0.0;
  }

  // Yang & West, NASA NTRS 20160009746, Eq. (2):
  //   Re = nu / sqrt(g R^3)   (inverse Reynolds parameter)
  // Deep-tank Mikishev limit, Eq. (4): gamma = 0.79 / sqrt(Re_reynolds)
  // which is identical to gamma = 0.79 * Re_inv^(1/2)
  // = 0.79 * (nu^2 / (g R^3))^(1/4).
  const double re_inv =
      kinematic_viscosity_m2_s / std::sqrt(axial_accel_mps2 * radius_m * radius_m * radius_m);
  const double gamma_deep = 0.79 * std::sqrt(re_inv);

  const double hr = fill_height_m / radius_m;
  if (hr > 1.0) {
    return gamma_deep;
  }

  // Finite-depth Mikishev factor, Yang & West Eq. (3):
  //   gamma = (0.79/Re_reynolds_like) * [1 + 0.318*(h/R)*sinh(1.84 h/R)/(cosh(1.84 h/R)-1)
  //            + 1 / ((h/R) * sinh(1.84 h/R))]
  // The NASA note writes the prefactor as 0.79/Re with Re the inverse-Reynolds
  // parameter in one place and the Reynolds number in another. We keep the
  // deep-tank magnitude from the (nu^2/(g R^3))^(1/4) form, which matches the
  // published 0.79/sqrt(Re) identity, and apply only the bracketed fill factor.
  const double s = std::sinh(1.84 * hr);
  const double c = std::cosh(1.84 * hr);
  require(s > 0.0 && c > 1.0, "invalid fill factor");
  const double factor = 1.0 + 0.318 * hr * s / (c - 1.0) + 1.0 / (hr * s);
  return gamma_deep * factor;
}

double bond_number(double density_kg_m3, double axial_accel_mps2, double radius_m,
                   double surface_tension_n_m) {
  require_finite(density_kg_m3, "density_kg_m3");
  require_finite(axial_accel_mps2, "axial_accel_mps2");
  require_finite(radius_m, "radius_m");
  require_finite(surface_tension_n_m, "surface_tension_n_m");
  require(density_kg_m3 > 0.0, "density must be positive");
  require(radius_m > 0.0, "radius must be positive");
  require(surface_tension_n_m > 0.0, "surface tension must be positive");
  const double a = std::max(axial_accel_mps2, 0.0);
  return density_kg_m3 * a * radius_m * radius_m / surface_tension_n_m;
}

std::string bond_regime(double bond) {
  require_finite(bond, "bond");
  require(bond >= 0.0, "bond must be non-negative");
  // NASA Marshall/SLS LBM note, NTRS 20160008014: Bo < 10 is surface-tension dominated.
  // arXiv 2605.00168: curvature shifts the low-order slosh spectrum once Bo <~ 1.
  if (bond < 1.0) {
    return "invalid_capillary";
  }
  if (bond < 10.0) {
    return "marginal_low_bond";
  }
  return "gravity_driven";
}

SloshModel build_slosh_model(const CylinderGeometry& geom,
                             const FluidProperties& fluid,
                             double axial_accel_mps2,
                             double damping_override) {
  validate_geometry(geom);
  const double area = kPi * geom.radius_m * geom.radius_m;
  const double liquid_mass = fluid.density_kg_m3 * area * geom.fill_height_m;
  SloshModel model;
  model.liquid_mass_kg = liquid_mass;
  model.fill_height_m = geom.fill_height_m;
  model.mode1 = cylindrical_pendulum_mode(geom, liquid_mass, std::max(axial_accel_mps2, 0.0), 1);
  model.fixed_mass_kg = std::max(liquid_mass - model.mode1.mass_kg, 0.0);

  // Rest center of mass of a flat-bottom cylinder is at h/2.
  // Pendulum bob at rest sits one length below the hinge.
  const double z_cg = 0.5 * geom.fill_height_m;
  const double z_bob = model.mode1.hinge_from_bottom_m - model.mode1.length_m;
  if (model.fixed_mass_kg > 1.0e-9) {
    model.fixed_mass_from_bottom_m =
        (liquid_mass * z_cg - model.mode1.mass_kg * z_bob) / model.fixed_mass_kg;
  } else {
    model.fixed_mass_from_bottom_m = z_cg;
  }

  const double nu = fluid.dynamic_viscosity_pa_s / fluid.density_kg_m3;
  if (damping_override >= 0.0) {
    require(damping_override < 1.0, "damping override must be a ratio < 1");
    model.damping_ratio = damping_override;
  } else if (axial_accel_mps2 > 0.0) {
    model.damping_ratio =
        mikishev_damping_ratio(nu, axial_accel_mps2, geom.radius_m, geom.fill_height_m);
  } else {
    model.damping_ratio = 0.0;
  }

  model.bond_number =
      bond_number(fluid.density_kg_m3, axial_accel_mps2, geom.radius_m, fluid.surface_tension_n_m);
  model.regime = bond_regime(model.bond_number);
  model.pendulum_model_valid = model.regime == "gravity_driven";
  return model;
}

}  // namespace slosh
