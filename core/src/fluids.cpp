#include "slosh/fluids.hpp"

#include "slosh/status.hpp"

namespace slosh {

FluidProperties fluid_by_id(const std::string& id) {
  if (id == "lox" || id == "LOX" || id == "oxygen") {
    return FluidProperties{
        "lox",
        "Saturated liquid oxygen at 0.10000 MPa",
        90.062,
        1141.8,
        0.013177,
        0.00019532,
        "NIST Chemistry WebBook SRD 69, oxygen saturation at 0.10000 MPa; "
        "density Schmidt & Wagner 1985 / Stewart et al. 1991; "
        "surface tension Mulero et al. 2012; viscosity Lemmon & Jacobsen 2004.",
    };
  }
  if (id == "lch4" || id == "LCH4" || id == "methane") {
    return FluidProperties{
        "lch4",
        "Saturated liquid methane at 0.10000 MPa",
        111.51,
        422.59,
        0.012952,
        0.00011716,
        "NIST Chemistry WebBook SRD 69, methane saturation at 0.10000 MPa; "
        "density Setzmann & Wagner 1991; surface tension Mulero et al. 2012.",
    };
  }
  if (id == "ln2" || id == "LN2" || id == "nitrogen") {
    return FluidProperties{
        "ln2",
        "Saturated liquid nitrogen at 0.10000 MPa",
        77.244,
        806.59,
        0.0089049,
        0.00016137,
        "NIST Chemistry WebBook SRD 69, nitrogen saturation at 0.10000 MPa; "
        "density Span et al. 2000; surface tension Mulero et al. 2012; "
        "viscosity Lemmon & Jacobsen 2004.",
    };
  }
  if (id == "water" || id == "h2o") {
    return FluidProperties{
        "water",
        "Water at 20 C",
        293.15,
        998.0,
        0.0728,
        998.0 * 1.007e-6,
        "Boisneau et al., EUCASS 2019-0841, Table 1: water at 20 C, "
        "density 998 kg/m^3, surface tension 0.0728 N/m, "
        "kinematic viscosity 1.007e-6 m^2/s.",
    };
  }
  throw InputError("unknown fluid id: " + id);
}

}  // namespace slosh
