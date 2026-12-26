#include "slosh/control.hpp"
#include "slosh/simulation.hpp"

#include <gtest/gtest.h>

TEST(Control, PdProducesRestoringTorque) {
  slosh::Controller pd(slosh::ControllerKind::kPd);
  slosh::VecX x{};
  x[2] = 0.05;
  x[6] = 0.05;
  const auto u = pd.compute(slosh::representative_orbital_stack(), x, {}, 0.0);
  EXPECT_LT(u.torque_1_nm + u.torque_2_nm, 0.0);
}

TEST(Control, MpcFallsBackWhenAskedForInvalidPlantIsNotRequired) {
  slosh::MpcConfig mpc;
  mpc.horizon = 8;
  slosh::Controller controller(slosh::ControllerKind::kMpc, {}, mpc);
  auto stack = slosh::representative_orbital_stack();
  slosh::VecX x{};
  x[5] = stack.vehicle1.dock_port_from_cm_m - stack.vehicle2.dock_port_from_cm_m;
  x[2] = 0.03;
  x[6] = 0.03;
  slosh::ControlCommand manual;
  manual.axial_force_1_n = 500.0;
  manual.axial_force_2_n = 500.0;
  const auto u = controller.compute(stack, x, manual, 0.0);
  EXPECT_TRUE(controller.status().applied == slosh::ControllerKind::kMpc ||
              controller.status().applied == slosh::ControllerKind::kPd);
  EXPECT_NEAR(u.axial_force_1_n, 500.0, 1e-12);
}
