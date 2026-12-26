#include "slosh/integrator.hpp"

#include "slosh/status.hpp"

namespace slosh {
namespace {

VecX axpy_state(const VecX& state, const VecX& deriv, double scale) {
  VecX out{};
  for (int i = 0; i < kNx; ++i) {
    out[i] = state[i] + scale * deriv[i];
  }
  return out;
}

}  // namespace

VecX rk4_step(const StackConfig& config, const VecX& state, const ControlCommand& u, double dt) {
  require_finite(dt, "dt");
  require(dt > 0.0 && dt <= 0.05, "dt must be in (0, 0.05] s");
  const VecX k1 = dynamics_derivative(config, state, u);
  const VecX k2 = dynamics_derivative(config, axpy_state(state, k1, 0.5 * dt), u);
  const VecX k3 = dynamics_derivative(config, axpy_state(state, k2, 0.5 * dt), u);
  const VecX k4 = dynamics_derivative(config, axpy_state(state, k3, dt), u);
  VecX next{};
  for (int i = 0; i < kNx; ++i) {
    next[i] = state[i] + (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    require_finite(next[i], "integrated state");
  }
  return next;
}

}  // namespace slosh
