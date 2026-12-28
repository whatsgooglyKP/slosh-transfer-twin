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

TEST(Control, MpcSolvesAndCommandsRestoringTorque) {
  slosh::Controller controller(slosh::ControllerKind::kMpc);
  auto stack = slosh::representative_orbital_stack();
  slosh::VecX x = slosh::default_initial_state(stack);
  x[2] = 0.02;
  x[6] = 0.02;
  slosh::ControlCommand manual;
  manual.axial_force_1_n = 2500.0;
  manual.axial_force_2_n = 2500.0;
  const auto u = controller.compute(stack, x, manual, 0.0);
  EXPECT_EQ(controller.status().applied, slosh::ControllerKind::kMpc);
  EXPECT_TRUE(controller.status().mpc_ok);
  EXPECT_LT(u.torque_1_nm + u.torque_2_nm, 0.0);
}

TEST(Control, MpcBeatsPdOnPitchSloshAndEffort) {
  auto run = [](slosh::ControllerKind kind) {
    slosh::SimRequest req;
    req.stack = slosh::representative_orbital_stack();
    req.initial_state = slosh::default_initial_state(req.stack);
    req.initial_state[2] = 0.03;
    req.initial_state[6] = 0.03;
    req.initial_state[3] = 0.06;
    req.initial_state[7] = -0.03;
    req.duration_s = 8.0;
    req.dt_s = 0.005;
    req.output_dt_s = 0.05;
    req.control_dt_s = 0.02;
    req.controller = kind;
    req.manual.axial_force_1_n = 2500.0;
    req.manual.axial_force_2_n = 2500.0;
    req.disturbance_torque_nm = 12000.0;
    req.disturbance_start_s = 0.4;
    req.disturbance_duration_s = 0.3;
    return slosh::run_simulation(req);
  };
  const auto pd = run(slosh::ControllerKind::kPd);
  const auto mpc = run(slosh::ControllerKind::kMpc);
  EXPECT_EQ(mpc.mpc_fallback_count, 0);
  EXPECT_LT(mpc.rms_pitch_rad, pd.rms_pitch_rad);
  EXPECT_LT(mpc.control_effort_nms, pd.control_effort_nms);
  double pd_slosh = 0.0;
  double mpc_slosh = 0.0;
  for (const auto& sample : pd.samples) {
    pd_slosh += sample.state[3] * sample.state[3] + sample.state[7] * sample.state[7];
  }
  for (const auto& sample : mpc.samples) {
    mpc_slosh += sample.state[3] * sample.state[3] + sample.state[7] * sample.state[7];
  }
  EXPECT_LT(mpc_slosh, pd_slosh);
}

TEST(Control, MpcPassesStage15WithLowerLateralLoadThanPd) {
  auto run = [](slosh::ControllerKind kind) {
    slosh::SimRequest req;
    req.stack = slosh::representative_orbital_stack();
    req.stack.vehicle1.tank.fill_fraction = 0.45;
    req.stack.vehicle2.tank.fill_fraction = 0.50;
    req.stack.limit_docked_torque = true;
    req.initial_state = slosh::default_initial_state(req.stack);
    req.initial_state[3] = 0.04;
    req.duration_s = 8.0;
    req.dt_s = 0.005;
    req.output_dt_s = 0.05;
    req.control_dt_s = 0.02;
    req.controller = kind;
    req.manual.axial_force_1_n = 2500.0;
    req.manual.axial_force_2_n = 2500.0;
    req.undock_time_s = 1.0;
    req.separation_force_n = 1800.0;
    req.separation_duration_s = 0.5;
    return slosh::run_simulation(req);
  };
  const auto pd = run(slosh::ControllerKind::kPd);
  const auto mpc = run(slosh::ControllerKind::kMpc);
  EXPECT_EQ(mpc.mpc_fallback_count, 0);
  EXPECT_GE(mpc.final_clearance_m, 0.22);
  EXPECT_LE(mpc.peak_abs_slosh_rad, 0.06);
  EXPECT_LE(mpc.peak_lateral_load_n, 300.0);
  EXPECT_LT(mpc.peak_lateral_load_n, pd.peak_lateral_load_n);
}
