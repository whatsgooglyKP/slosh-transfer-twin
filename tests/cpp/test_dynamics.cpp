#include "slosh/dynamics.hpp"
#include "slosh/integrator.hpp"
#include "slosh/simulation.hpp"

#include <algorithm>
#include <cmath>

#include <gtest/gtest.h>

TEST(Dynamics, DefaultStatePlacesDockPortsTogether) {
  const auto stack = slosh::representative_orbital_stack();
  slosh::VecX x{};
  x[5] = stack.vehicle1.dock_port_from_cm_m - stack.vehicle2.dock_port_from_cm_m;
  const auto d = slosh::diagnose(stack, x, {});
  EXPECT_NEAR(d.loads.axial_stretch_m, 0.0, 1e-12);
  EXPECT_NEAR(d.loads.lateral_stretch_m, 0.0, 1e-12);
}

TEST(Dynamics, UndampedGroundPendulumOscillatesNearAnalyticalFrequency) {
  auto stack = slosh::eucass_ground_tank();
  stack.damping_override = 0.0;
  slosh::VecX x{};
  x[5] = stack.vehicle1.dock_port_from_cm_m - stack.vehicle2.dock_port_from_cm_m;
  x[3] = 0.08;  // small initial slosh angle, rad
  const double dt = 0.002;
  double t = 0.0;
  double prev = x[3];
  double first_zero = -1.0;
  double second_zero = -1.0;
  for (int i = 0; i < 4000; ++i) {
    x = slosh::rk4_step(stack, x, {}, dt);
    t += dt;
    if (prev > 0.0 && x[3] <= 0.0) {
      if (first_zero < 0.0) {
        first_zero = t;
      } else {
        second_zero = t;
        break;
      }
    }
    prev = x[3];
  }
  ASSERT_GT(first_zero, 0.0);
  ASSERT_GT(second_zero, first_zero);
  // Successive positive-to-negative crossings are one period apart.
  const double period = second_zero - first_zero;
  const double freq = 1.0 / period;
  EXPECT_NEAR(freq, 1.98, 0.15);
}

TEST(Dynamics, UndampedEnergyDriftStaysSmall) {
  auto stack = slosh::representative_orbital_stack();
  stack.damping_override = 0.0;
  stack.dock.axial_damping_n_s_m = 0.0;
  stack.dock.lateral_damping_n_s_m = 0.0;
  stack.dock.torsion_damping_nm_s_rad = 0.0;
  slosh::VecX x = slosh::default_initial_state(stack);
  x[3] = 0.04;
  x[2] = 0.01;
  x[6] = 0.01;
  slosh::ControlCommand u;
  const double e0 = slosh::diagnose(stack, x, u).mechanical_energy_j;
  for (int i = 0; i < 400; ++i) {
    x = slosh::rk4_step(stack, x, u, 0.002);
  }
  const double e1 = slosh::diagnose(stack, x, u).mechanical_energy_j;
  EXPECT_NEAR(e1, e0, 0.02 * std::max(1.0, std::abs(e0)));
}

TEST(Dynamics, EnergyDoesNotBlowUpOnShortFreeCoast) {
  auto stack = slosh::representative_orbital_stack();
  stack.damping_override = 0.0;
  stack.environment.gravity_mps2 = 0.0;
  slosh::VecX x{};
  x[5] = stack.vehicle1.dock_port_from_cm_m - stack.vehicle2.dock_port_from_cm_m;
  x[3] = 0.05;
  slosh::ControlCommand u;
  u.axial_force_1_n = 400.0;
  u.axial_force_2_n = 400.0;
  const auto d0 = slosh::diagnose(stack, x, u);
  for (int i = 0; i < 200; ++i) {
    x = slosh::rk4_step(stack, x, u, 0.004);
  }
  const auto d1 = slosh::diagnose(stack, x, u);
  EXPECT_TRUE(std::isfinite(d1.mechanical_energy_j));
  EXPECT_LT(std::abs(d1.loads.lateral_n), 1.0e6);
  EXPECT_GT(d0.kinetic_j + 1.0, 0.0);
}
