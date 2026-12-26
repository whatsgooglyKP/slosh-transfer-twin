#pragma once

#include "slosh/dynamics.hpp"

namespace slosh {

VecX rk4_step(const StackConfig& config, const VecX& state, const ControlCommand& u, double dt);

}  // namespace slosh
