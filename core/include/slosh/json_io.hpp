#pragma once

#include <string>

#include "slosh/simulation.hpp"

namespace slosh {

std::string simulation_result_json(const SimResult& result);
SimRequest request_from_flat_json(const std::string& json);

}  // namespace slosh
