#include "slosh/process.hpp"
#include "slosh/status.hpp"

#include <gtest/gtest.h>

TEST(Process, DockingEnvelopeUsesIdssStandIn) {
  slosh::ProcessRequest req;
  req.stage = "docking";
  req.knob1 = 0.08;
  req.knob2 = 0.01;
  req.knob3 = 0.02;
  req.knob4 = 1.0;
  const auto ok = slosh::run_process(req);
  EXPECT_TRUE(ok.flag);

  req.knob1 = 0.30;
  const auto bad = slosh::run_process(req);
  EXPECT_FALSE(bad.flag);
}

TEST(Process, SettlingFlagsLowBond) {
  slosh::ProcessRequest req;
  req.stage = "settling";
  req.duration_s = 4.0;
  req.dt_s = 0.05;
  req.knob1 = 1.0e-6;
  const auto low = slosh::run_process(req);
  EXPECT_LT(low.metric_b, 10.0);
  EXPECT_FALSE(low.flag);
}

TEST(Process, UnknownStageRejected) {
  slosh::ProcessRequest req;
  req.stage = "not_a_stage";
  EXPECT_THROW(slosh::run_process(req), slosh::InputError);
}
