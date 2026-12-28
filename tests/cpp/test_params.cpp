#include "slosh/params.hpp"
#include "slosh/status.hpp"

#include <cmath>

#include <gtest/gtest.h>

TEST(Params, EucassBenchPendulumMatchesPublishedFrequencyAndLength) {
  // Boisneau et al., EUCASS 2019-0841: R = 11.5 cm, h = 15 cm, g = 9.81 m/s^2.
  // Table 4 Dodge values: L1 = 6.4 cm, f1 = 1.98 Hz, m1 = 2.13 kg.
  slosh::CylinderGeometry geom{0.115, 0.15};
  const double rho = 998.0;
  const double m_liq = rho * 3.14159265358979323846 * 0.115 * 0.115 * 0.15;
  const auto mode = slosh::cylindrical_pendulum_mode(geom, m_liq, 9.81, 1);
  EXPECT_NEAR(mode.length_m, 0.064, 0.001);  // 1 mm on a 64 mm length
  EXPECT_NEAR(mode.natural_frequency_hz, 1.98, 0.02);
  EXPECT_NEAR(mode.mass_kg, 2.13, 0.03);
  // Dodge 2000 hinge offset from the free surface is tabulated as -4.1 cm.
  EXPECT_NEAR(mode.hinge_from_bottom_m - 0.15, -0.041, 0.002);
}

TEST(Params, FrequencyMatchesCylindricalDispersion) {
  slosh::CylinderGeometry geom{0.115, 0.15};
  const auto mode = slosh::cylindrical_pendulum_mode(geom, 6.22, 9.81, 1);
  const double omega = std::sqrt((9.81 / 0.115) * 1.841 * std::tanh(1.841 * 0.15 / 0.115));
  EXPECT_NEAR(mode.natural_frequency_hz, omega / (2.0 * 3.14159265358979323846), 1.0e-9);
}

TEST(Params, BondRegimeFlags) {
  EXPECT_EQ(slosh::bond_regime(0.4), "invalid_capillary");
  EXPECT_EQ(slosh::bond_regime(4.0), "marginal_low_bond");
  EXPECT_EQ(slosh::bond_regime(25.0), "gravity_driven");
}

TEST(Params, MikishevFiniteDepthMatchesYangWestEquation3) {
  const double nu = 1.0e-6;
  const double g = 9.81;
  const double radius = 1.0;
  const double re = nu / std::sqrt(g * radius * radius * radius);
  const double ratios[4] = {0.3, 0.6, 1.0, 2.0};
  for (double hr : ratios) {
    const double gamma = slosh::mikishev_damping_ratio(nu, g, radius, hr * radius);
    double expected = 0.79 * std::sqrt(re);
    if (hr <= 1.0) {
      const double s = std::sinh(1.84 * hr);
      const double c = std::cosh(1.84 * hr);
      expected *= 1.0 + (0.318 / s) * (1.0 + (1.0 - hr) / c);
    }
    EXPECT_NEAR(gamma, expected, 1.0e-12) << "h/R=" << hr;
  }
}

TEST(Params, RejectsNonPositiveRadius) {
  slosh::CylinderGeometry geom{0.0, 0.15};
  EXPECT_THROW(slosh::cylindrical_pendulum_mode(geom, 1.0, 9.81, 1), slosh::InputError);
}
