#pragma once

#include <string>

#include "slosh/fluids.hpp"

namespace slosh {

// First three roots of J1'(xi) = 0 used by Dodge (2000) Table 3.2.
// xi1 = 1.841, xi2 = 5.329, xi3 = 8.531.
double bessel_j1_prime_root(int mode_index_1based);

struct CylinderGeometry {
  double radius_m = 0.0;
  double fill_height_m = 0.0;
};

struct PendulumMode {
  int mode = 1;
  double xi = 0.0;
  double length_m = 0.0;
  double mass_kg = 0.0;
  // Hinge location measured from the tank bottom, metres.
  double hinge_from_bottom_m = 0.0;
  double natural_frequency_hz = 0.0;
};

struct SloshModel {
  double liquid_mass_kg = 0.0;
  double fill_height_m = 0.0;
  PendulumMode mode1;
  double fixed_mass_kg = 0.0;
  double fixed_mass_from_bottom_m = 0.0;
  double damping_ratio = 0.0;
  double bond_number = 0.0;
  // "gravity_driven", "marginal_low_bond", or "invalid_capillary"
  std::string regime;
  bool pendulum_model_valid = false;
};

// Dodge (2000) / Bauer cylindrical closed forms, as tabulated in Dodge Table 3.2
// and reproduced by Boisneau et al., EUCASS 2019-0841.
PendulumMode cylindrical_pendulum_mode(const CylinderGeometry& geom,
                                       double liquid_mass_kg,
                                       double axial_accel_mps2,
                                       int mode_index_1based);

// Mikishev & Dorozhkin deep-tank limit as quoted by Dodge (2000) Eq. (2.6b)
// and Yang & West, NASA NTRS 20160009746 Eq. (4):
//   gamma = 0.79 * (nu^2 / (a * R^3))^(1/4)
// Finite-depth correction uses the published Mikishev factor from the same
// NASA note, Eq. (3). Invalid when a <= 0.
double mikishev_damping_ratio(double kinematic_viscosity_m2_s,
                              double axial_accel_mps2,
                              double radius_m,
                              double fill_height_m);

double bond_number(double density_kg_m3, double axial_accel_mps2, double radius_m,
                   double surface_tension_n_m);

std::string bond_regime(double bond);

SloshModel build_slosh_model(const CylinderGeometry& geom,
                             const FluidProperties& fluid,
                             double axial_accel_mps2,
                             double damping_override = -1.0);

}  // namespace slosh
