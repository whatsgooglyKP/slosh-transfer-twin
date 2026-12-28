#pragma once

#include <cmath>
#include <stdexcept>
#include <string>

namespace slosh {

class InputError : public std::invalid_argument {
 public:
  explicit InputError(const std::string& message) : std::invalid_argument(message) {}
};

inline void require(bool condition, const std::string& message) {
  if (!condition) {
    throw InputError(message);
  }
}

inline void require_finite(double value, const std::string& name) {
  require(std::isfinite(value), name + " must be finite");
}

}  // namespace slosh
