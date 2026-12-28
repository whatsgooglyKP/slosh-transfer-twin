#pragma once

#include <string>

namespace slosh {

// Saturated-liquid properties used only for Bond-number and damping labels.
// Cryogen values: NIST Chemistry WebBook SRD 69, saturation at P = 0.10000 MPa.
// Water values: Boisneau et al., EUCASS 2019-0841, Table 1 (20 °C).
struct FluidProperties {
  std::string id;
  std::string name;
  double temperature_k;
  double density_kg_m3;
  double surface_tension_n_m;
  double dynamic_viscosity_pa_s;
  std::string source;
};

FluidProperties fluid_by_id(const std::string& id);

}  // namespace slosh
