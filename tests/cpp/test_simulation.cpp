#include "slosh/simulation.hpp"
#include "slosh/status.hpp"

#include <gtest/gtest.h>

TEST(Simulation, RejectsBadDuration) {
  slosh::SimRequest req;
  req.stack = slosh::representative_orbital_stack();
  req.initial_state = slosh::default_initial_state(req.stack);
  req.duration_s = -1.0;
  EXPECT_THROW(slosh::run_simulation(req), slosh::InputError);
}

TEST(Simulation, SeededManualRunIsDeterministic) {
  slosh::SimRequest req;
  req.stack = slosh::representative_orbital_stack();
  req.initial_state = slosh::default_initial_state(req.stack);
  req.initial_state[3] = 0.04;
  req.duration_s = 1.0;
  req.dt_s = 0.005;
  req.output_dt_s = 0.05;
  req.manual.axial_force_1_n = 600.0;
  req.manual.axial_force_2_n = 600.0;
  req.seed = 7;
  const auto a = slosh::run_simulation(req);
  const auto b = slosh::run_simulation(req);
  ASSERT_EQ(a.samples.size(), b.samples.size());
  EXPECT_DOUBLE_EQ(a.samples.back().state[3], b.samples.back().state[3]);
  EXPECT_DOUBLE_EQ(a.peak_abs_slosh_rad, b.peak_abs_slosh_rad);
}

TEST(Simulation, TransferMovesFill) {
  slosh::SimRequest req;
  req.stack = slosh::representative_orbital_stack();
  req.initial_state = slosh::default_initial_state(req.stack);
  req.duration_s = 2.0;
  req.dt_s = 0.01;
  req.output_dt_s = 0.1;
  req.manual.axial_force_1_n = 800.0;
  req.manual.axial_force_2_n = 800.0;
  req.manual.transfer_rate_kg_s = 40.0;
  const auto result = slosh::run_simulation(req);
  EXPECT_LT(result.final_fill1, req.stack.vehicle1.tank.fill_fraction);
  EXPECT_GT(result.final_fill2, req.stack.vehicle2.tank.fill_fraction);
  EXPECT_GT(result.transferred_kg, 50.0);
}
