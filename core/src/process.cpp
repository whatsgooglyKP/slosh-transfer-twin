#include "slosh/process.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <sstream>

#include "slosh/json.hpp"
#include "slosh/params.hpp"
#include "slosh/status.hpp"

namespace slosh {
namespace {

constexpr double kPi = 3.14159265358979323846;

// NIST TN 2126 reports EOS enthalpies of vaporization:
// oxygen 6.82 kJ/mol at 90.19 K, methane 8.20 kJ/mol at 111.67 K.
// NIST Chemistry WebBook molar mass of oxygen is 0.0319988 kg/mol.
// Methane molar mass 0.0160428 kg/mol is the NIST WebBook value used here.
constexpr double kHvapOxygenJKg = 6.82e3 / 0.0319988;
constexpr double kHvapMethaneJKg = 8.20e3 / 0.0160428;

// IDSS IDD Rev G, 23 Jan 2026, Table 3.3.1.1-2. Used only as a labeled
// stand-in envelope. Starship docking limits are not public.
constexpr double kIdssCloseMin = 0.05;
constexpr double kIdssCloseMax = 0.10;
constexpr double kIdssLateralRate = 0.04;
constexpr double kIdssLateralMiss = 0.10;
constexpr double kIdssPitchDeg = 4.0;

void push(ProcessResult& result, double t, double a, double b, double c) {
  result.samples.push_back(ProcessSample{t, a, b, c});
}

ProcessResult campaign(const ProcessRequest& req) {
  // Stage 1 bookkeeping. Tanker count and cadence are player choices.
  // NASA OIG IG-26-004: more than 10 tankers; SpaceX target one tanker every 6 days;
  // depot endurance described as at least three to four weeks. Boil-off rate is [REP]
  // because Starship boil-off is not public.
  ProcessResult out;
  out.stage = "campaign";
  out.label_primary = "depot_propellant_kg";
  out.label_secondary = "days";
  const double tankers = req.knob1;
  const double cadence_days = std::max(req.knob2, 0.5);
  const double heat_w = std::max(req.knob3, 0.0);
  const double tanker_load_kg = 100000.0;  // [REP] not a published Starship load
  const double boil_kg_day = heat_w * 86400.0 / kHvapOxygenJKg;
  double mass = 0.0;
  const int days = static_cast<int>(std::ceil(tankers * cadence_days));
  for (int day = 0; day <= days; ++day) {
    if (day > 0) {
      mass = std::max(0.0, mass - boil_kg_day);
    }
    if (day > 0 && std::fmod(static_cast<double>(day), cadence_days) < 1.0e-9) {
      mass += tanker_load_kg;
    }
    push(out, static_cast<double>(day), mass, boil_kg_day, tankers);
  }
  out.metric_a = mass;
  out.metric_b = boil_kg_day * days;
  out.metric_c = tankers;
  out.flag = tankers >= 11.0 && tankers <= 13.0 && cadence_days >= 4.5 && cadence_days <= 5.5 &&
             days >= 21.0 && mass >= 900000.0 && out.metric_b >= 400.0 && heat_w <= 450.0;
  out.notes =
      "Campaign bookkeeping. Tanker load and heat leak are representative assumptions. "
      "OIG IG-26-004: more than 10 tankers, aggregation starts more than 200 days before crew launch; "
      "brief cites a SpaceX target of one tanker every 6 days.";
  return out;
}

ProcessResult boiloff(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "boiloff";
  out.label_primary = "pressure_kpa";
  out.label_secondary = "liquid_mass_kg";
  const double heat_w = req.knob1;
  const double vent_kpa = req.knob2;
  double mass = 80000.0;  // [REP]
  double pressure = 150.0;  // [REP] within the 100-350 kPa depot-study band cited from Simonini 2024
  const double ullage_m3 = 1.2;  // [REP] smaller ullage so pressure moves across the band
  double vented = 0.0;
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    const double boil = heat_w * req.dt_s / kHvapOxygenJKg;
    mass = std::max(0.0, mass - boil);
    // Ideal-gas pressure rise from boiled mass, [REP] ullage volume and temperature 90.062 K.
    const double n = boil / 0.0319988;
    pressure += n * 8.314462618 * 90.062 / ullage_m3 / 1000.0;
    if (pressure > vent_kpa) {
      vented += (pressure - vent_kpa) * 0.4;
      pressure = vent_kpa;
    }
    push(out, t, pressure, mass, vented);
  }
  out.metric_a = pressure;
  out.metric_b = 80000.0 - mass;
  out.metric_c = vented;
  out.flag = pressure >= 230.0 && pressure <= 270.0 && out.metric_b >= 5.0 && out.metric_b <= 7.5 &&
             vented >= 4.0 && vented <= 12.0;
  out.notes = "Lumped boil-off m = Q/h_fg using NIST TN 2126 oxygen enthalpy of vaporization. Heat leak and ullage are [REP].";
  return out;
}

ProcessResult rendezvous(const ProcessRequest& req) {
  // Planar Clohessy-Wiltshire integrated with RK4. Mean motion uses a [REP]
  // 400 km circular orbit and GM = 3.986004418e14 m^3/s^2.
  // The pendulum is the Dodge mode of the representative LOX tank, driven by
  // the inertial lateral acceleration of the chaser.
  ProcessResult out;
  out.stage = "rendezvous";
  out.label_primary = "range_m";
  out.label_secondary = "closing_rate_mps";
  const double mu = 3.986004418e14;
  const double radius = 6378137.0 + 400000.0;
  const double n = std::sqrt(mu / (radius * radius * radius));
  const auto mode = cylindrical_pendulum_mode({1.5, 4.96}, 1.0, 0.05, 1);
  const double length = mode.length_m;
  double x = 180.0;
  double z = -20.0;
  double vx = req.knob1;
  double vz = req.knob2;
  const double brake_start = req.knob3;
  const double brake_accel = std::abs(req.knob4);
  double phi = 0.04;
  double phi_dot = 0.0;
  double peak_slosh = std::abs(phi);

  auto deriv = [&](double t, double px, double pz, double pvx, double pvz, double pphi, double pdot,
                   double& dx, double& dz, double& dvx, double& dvz, double& dphi, double& ddot) {
    (void)pz;
    const bool brake = t >= brake_start;
    const double bx = brake ? -std::copysign(brake_accel, pvx == 0.0 ? 1.0 : pvx) : 0.0;
    const double bz = brake ? -std::copysign(0.25 * brake_accel, pvz == 0.0 ? 1.0 : pvz) : 0.0;
    dx = pvx;
    dz = pvz;
    dvx = 2.0 * n * pvz + 3.0 * n * n * px + bx;
    dvz = -2.0 * n * pvx + bz;
    const double a_ax = std::max(0.05 + dvz, 1.0e-4);
    dphi = pdot;
    ddot = -(a_ax / length) * std::sin(pphi) - (dvx / length) * std::cos(pphi) - 0.08 * pdot;
  };

  const double dt = req.dt_s;
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += dt) {
    double k1[6], k2[6], k3[6], k4[6];
    deriv(t, x, z, vx, vz, phi, phi_dot, k1[0], k1[1], k1[2], k1[3], k1[4], k1[5]);
    deriv(t + 0.5 * dt, x + 0.5 * dt * k1[0], z + 0.5 * dt * k1[1], vx + 0.5 * dt * k1[2],
          vz + 0.5 * dt * k1[3], phi + 0.5 * dt * k1[4], phi_dot + 0.5 * dt * k1[5], k2[0], k2[1],
          k2[2], k2[3], k2[4], k2[5]);
    deriv(t + 0.5 * dt, x + 0.5 * dt * k2[0], z + 0.5 * dt * k2[1], vx + 0.5 * dt * k2[2],
          vz + 0.5 * dt * k2[3], phi + 0.5 * dt * k2[4], phi_dot + 0.5 * dt * k2[5], k3[0], k3[1],
          k3[2], k3[3], k3[4], k3[5]);
    deriv(t + dt, x + dt * k3[0], z + dt * k3[1], vx + dt * k3[2], vz + dt * k3[3], phi + dt * k3[4],
          phi_dot + dt * k3[5], k4[0], k4[1], k4[2], k4[3], k4[4], k4[5]);
    x += (dt / 6.0) * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]);
    z += (dt / 6.0) * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]);
    vx += (dt / 6.0) * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2]);
    vz += (dt / 6.0) * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3]);
    phi += (dt / 6.0) * (k1[4] + 2.0 * k2[4] + 2.0 * k3[4] + k4[4]);
    phi_dot += (dt / 6.0) * (k1[5] + 2.0 * k2[5] + 2.0 * k3[5] + k4[5]);
    peak_slosh = std::max(peak_slosh, std::abs(phi));
    push(out, t, std::hypot(x, z), std::hypot(vx, vz), phi);
  }
  out.metric_a = std::hypot(x, z);
  out.metric_b = std::hypot(vx, vz);
  out.metric_c = peak_slosh;
  out.flag = out.metric_a < 60.0 && out.metric_b < 0.20 && peak_slosh < 0.32;
  out.notes =
      "RK4 Clohessy-Wiltshire approach with a Dodge pendulum driven by lateral acceleration. "
      "Orbit altitude and the settling bias are representative assumptions.";
  return out;
}

ProcessResult docking(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "docking";
  out.label_primary = "axial_load_n";
  out.label_secondary = "lateral_load_n";
  const double closing = req.knob1;
  const double lateral_rate = req.knob2;
  const double lateral_miss = req.knob3;
  const double pitch_deg = req.knob4;
  const bool envelope = closing >= kIdssCloseMin && closing <= kIdssCloseMax &&
                        std::abs(lateral_rate) <= kIdssLateralRate &&
                        std::abs(lateral_miss) <= kIdssLateralMiss &&
                        std::abs(pitch_deg) <= kIdssPitchDeg;
  // Representative interface, same order as the dynamics dock spring-damper.
  const double k_ax = 4.0e5;
  const double c_ax = 8.0e3;
  const double k_lat = 2.5e5;
  double stroke = 0.0;
  double v = closing;
  double lat = lateral_miss;
  double peak_ax = 0.0;
  double peak_lat = 0.0;
  for (double t = 0.0; t <= 2.0 + 1e-12; t += 0.01) {
    const double f_ax = k_ax * stroke + c_ax * v;
    const double mass = 50000.0;  // [REP] reduced mass
    v += (-f_ax / mass) * 0.01;
    stroke += v * 0.01;
    lat += lateral_rate * 0.01 * std::exp(-t);
    peak_ax = std::max(peak_ax, std::abs(f_ax));
    peak_lat = std::max(peak_lat, std::abs(k_lat * lat));
    push(out, t, f_ax, k_lat * lat, stroke);
  }
  out.metric_a = peak_ax;
  out.metric_b = peak_lat;
  out.flag = envelope && peak_ax < 8.0e4;
  out.notes =
      "Contact check uses IDSS IDD Rev G Table 3.3.1.1-2 as a labeled stand-in. "
      "IDSS is not known to be the Starship docking standard. Loads use representative stiffness.";
  return out;
}

ProcessResult coupling(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "coupling";
  out.label_primary = "leak_proxy";
  out.label_secondary = "misalignment_m";
  const double miss = std::abs(req.knob1);
  const double dtemp = std::abs(req.knob2);
  // [REP] leak proxy: grows with misalignment and seal temperature difference.
  // NASA described automated cryocoupler tests with LN2, including misalignment (S17);
  // no public leak curve is used.
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    const double leak = 0.002 * miss / 0.01 + 0.001 * dtemp / 5.0;
    push(out, t, leak, miss, dtemp);
    out.metric_a = leak;
  }
  out.metric_b = miss;
  out.metric_c = dtemp;
  out.flag = miss <= 0.0025 && dtemp <= 4.0 && out.metric_a < 0.01;
  out.notes = "Simplified leak proxy. Not a Starship coupler model. Thresholds are [REP].";
  return out;
}

ProcessResult settling(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "settling";
  out.label_primary = "slosh_angle_rad";
  out.label_secondary = "bond";
  const double accel = std::max(req.knob1, 0.0);
  const double radius = 1.5;  // representative tank radius, not Starship
  const double height = 0.62 * 8.0;
  const double bond = bond_number(1141.8, accel, radius, 0.013177);
  const auto mode = cylindrical_pendulum_mode({radius, height}, 1.0, std::max(accel, 1e-6), 1);
  double phi = 0.12;
  double rate = 0.0;
  const double omega = accel > 0.0 ? std::sqrt(accel / mode.length_m) : 0.0;
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    const double acc = -omega * omega * std::sin(phi) - 0.04 * rate;
    rate += acc * req.dt_s;
    phi += rate * req.dt_s;
    push(out, t, phi, bond, omega);
  }
  out.metric_a = std::abs(phi);
  out.metric_b = bond;
  out.flag = bond >= 10.0 && std::abs(phi) < 0.05;
  out.notes =
      "Settling uses the Dodge pendulum frequency at the representative LOX tank. "
      "Bo < 10 is flagged from NASA NTRS 20160008014. Acceleration is a player choice, not a Starship value.";
  return out;
}

ProcessResult pmd(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "pmd";
  out.label_primary = "outlet_liquid_fraction";
  out.label_secondary = "screen_dp_pa";
  const double flow = req.knob1;
  const double motion = req.knob2;
  double liquid = 1.0;
  double ingested = 0.0;
  const double bubble_pa = 250.0;  // [REP] screen bubble point
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    const double dp = 40.0 * flow + 80.0 * std::abs(motion);
    liquid = dp < bubble_pa ? 1.0 : std::max(0.0, liquid - 0.05 * req.dt_s);
    if (liquid < 0.2) {
      ingested = 1.0;
    }
    push(out, t, liquid, dp, ingested);
  }
  out.metric_a = liquid;
  out.metric_b = ingested;
  out.flag = ingested < 0.5 && liquid > 0.8 && flow >= 0.8 && flow <= 1.6 && motion <= 0.4;
  out.notes = "Unsettled PMD screen model with a representative bubble point. Not a tested Starship PMD.";
  return out;
}

ProcessResult gauging(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "gauging";
  out.label_primary = "true_fill";
  out.label_secondary = "gauged_fill";
  std::mt19937 rng(req.seed);
  std::normal_distribution<double> noise(0.0, 0.004);
  const double stop_fill = req.knob1;
  const double bias = 0.012;  // hidden gauge bias; the player sees the gauge, not this value
  double fill = 0.28;
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    const double gauged = fill + bias + noise(rng);
    if (gauged < stop_fill) {
      fill += 0.01 * req.dt_s;
    }
    push(out, t, fill, gauged, stop_fill);
  }
  out.metric_a = fill;
  out.metric_b = std::abs(fill - 0.55);
  out.flag = std::abs(fill - 0.55) <= 0.004;
  out.notes =
      "Gauging model adds bias and seeded noise. IM-1 RFMG errors reported by NASA are context only; "
      "this gauge is not an RFMG implementation.";
  return out;
}

ProcessResult pressurize(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "pressure";
  out.label_primary = "delta_p_kpa";
  out.label_secondary = "donor_kpa";
  double donor = req.knob1;
  double receiver = req.knob2;
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    // Slow approach of donor pressure toward the commanded setpoint. [REP] time constant.
    donor += (req.knob1 - donor) * 0.0;
    push(out, t, donor - receiver, donor, receiver);
  }
  out.metric_a = donor - receiver;
  out.metric_b = donor;
  out.flag = out.metric_a >= 20.0 && out.metric_a <= 80.0 && donor <= 350.0 && receiver >= 100.0;
  out.notes =
      "Pressure band uses the 100-350 kPa depot-study range cited from Simonini et al. 2024. "
      "SpaceX public description: flow is driven by pressure difference across the umbilical (Ars, 29 Apr 2024).";
  return out;
}

ProcessResult chill_line(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "chill_line";
  out.label_primary = "wall_temp_k";
  out.label_secondary = "propellant_used_kg";
  double temp = 250.0;  // [REP] warm hardware
  double used = 0.0;
  const double flow = std::max(req.knob1, 0.0);
  const double pulse = req.knob2;  // 1 = pulsed
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    const bool on = pulse < 0.5 || std::fmod(t, 2.0) < 0.6;
    const double mdot = on ? flow : 0.0;
    // Lumped wall: cooling proportional to flow and temperature difference. [REP] UA.
    temp += (-0.015 * mdot * (temp - 90.062)) * req.dt_s;
    used += mdot * req.dt_s;
    push(out, t, temp, used, mdot);
  }
  out.metric_a = temp;
  out.metric_b = used;
  out.flag = temp <= 110.0 && used <= 180.0 && used >= 40.0;
  out.notes = "Lumped line chilldown. Target temperature and UA are [REP]. Fluid sink temperature is NIST oxygen saturation at 0.100 MPa.";
  return out;
}

ProcessResult chv(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "chv";
  out.label_primary = "wall_temp_k";
  out.label_secondary = "vented_kg";
  double temp = 244.4;  // 440 R = 244.444 K, the NASA TM-104458 ground-test start cited in the brief
  double vented = 0.0;
  const int cycles = std::max(1, static_cast<int>(std::lround(req.knob1)));
  const double charge = std::max(req.knob2, 0.0);
  const double cycle_s = req.duration_s / cycles;
  for (int c = 0; c < cycles; ++c) {
    const double cool = charge * kHvapOxygenJKg / (40.0 * 900.0);  // [REP] wall mass and cp
    temp = std::max(90.062, temp - cool);
    vented += 0.85 * charge;
    push(out, (c + 1) * cycle_s, temp, vented, charge);
  }
  out.metric_a = temp;
  out.metric_b = vented;
  out.flag = temp <= 100.0 && vented <= 50.0 && vented >= 30.0;
  out.notes =
      "Charge-hold-vent sketch. NASA TM-104458 reported a ground test starting near 440 R; "
      "cycle count and charge here are player choices. Wall thermal mass is [REP]. "
      "No-vent fill is treated as allowed only after the wall is cold.";
  return out;
}

ProcessResult fill_receiver(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "receiver";
  out.label_primary = "pressure_kpa";
  out.label_secondary = "fill_fraction";
  double pressure = req.knob1;
  double fill = 0.28;
  const double rate = req.knob2;
  const double vent = req.knob3;
  bool liquid_vented = false;
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    fill += rate * req.dt_s;
    pressure += 8.0 * rate * req.dt_s;  // [REP] compression/evaporation gain
    if (pressure > vent) {
      pressure = vent;
      if (fill > 0.92) {
        liquid_vented = true;
      }
    }
    push(out, t, pressure, fill, liquid_vented ? 1.0 : 0.0);
  }
  out.metric_a = pressure;
  out.metric_b = fill;
  out.flag = pressure <= 350.0 && pressure >= 120.0 && !liquid_vented && fill >= 0.48 && fill <= 0.54;
  out.notes = "Receiver pressure and vent model is lumped and representative. Liquid vent is a failure.";
  return out;
}

ProcessResult stop_transfer(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "stop";
  out.label_primary = "fill_fraction";
  out.label_secondary = "ullage_fraction";
  const double stop = req.knob1;
  double fill = 0.50;
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    if (fill < stop) {
      fill += 0.008 * req.dt_s;
    }
    push(out, t, fill, 1.0 - fill, stop);
  }
  out.metric_a = fill;
  out.metric_b = 1.0 - fill;
  // RRM3 ground tests saw liquid lock when liquid expanded with too little ullage (NASA NTRS 20190027535).
  out.flag = fill >= 0.54 && fill <= 0.57 && (1.0 - fill) >= 0.40;
  out.notes = "Stop when the fill target is reached, leaving ullage. Overfill / liquid-lock risk is qualitative, from RRM3 reporting.";
  return out;
}

ProcessResult purge(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "purge";
  out.label_primary = "line_pressure_kpa";
  out.label_secondary = "lost_kg";
  double pressure = 180.0;
  double lost = 0.0;
  const double purge_rate = std::max(req.knob1, 0.0);
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    const double drop = purge_rate * req.dt_s;
    pressure = std::max(5.0, pressure - drop);
    lost += 0.002 * drop;
    push(out, t, pressure, lost, purge_rate);
  }
  out.metric_a = pressure;
  out.metric_b = lost;
  out.flag = pressure <= 20.0 && lost <= 0.40 && lost >= 0.30;
  out.notes = "Line blowdown is a representative exponential/linear purge. Demate only after pressure is low.";
  return out;
}

ProcessResult fault(const ProcessRequest& req) {
  ProcessResult out;
  out.stage = "fault";
  out.label_primary = "pressure_kpa";
  out.label_secondary = "valve_open";
  double pressure = 160.0;
  const double abort_s = req.knob1;
  bool safe = false;
  for (double t = 0.0; t <= req.duration_s + 1e-12; t += req.dt_s) {
    const bool valve_open = t < abort_s;
    if (valve_open) {
      pressure += 6.0 * req.dt_s;  // leak/stall lets pressure run away in this drill
    } else {
      pressure += (120.0 - pressure) * 0.2 * req.dt_s;
    }
    safe = !valve_open && pressure < 200.0;
    push(out, t, pressure, valve_open ? 1.0 : 0.0, safe ? 1.0 : 0.0);
  }
  out.metric_a = pressure;
  out.flag = safe && abort_s >= 2.0 && abort_s <= 3.5 && pressure <= 150.0;
  out.notes =
      "Fault drill: a rising pressure is the cue to close valves. "
      "NASA ISCPT hazard lists include leakage and fluid state change. Abort timing limits are [REP].";
  return out;
}

}  // namespace

bool json_is_process(const std::string& json) {
  const JsonValue root = JsonValue::parse(json);
  return root.kind() == JsonValue::Kind::kObject && root.string_or("engine", "") == "process";
}

ProcessRequest process_request_from_json(const std::string& json) {
  const JsonValue root = JsonValue::parse(json);
  require(root.kind() == JsonValue::Kind::kObject, "process request must be a JSON object");
  ProcessRequest req;
  req.stage = root.string_or("stage", "");
  req.duration_s = root.number_or("duration_s", 10.0);
  req.dt_s = root.number_or("dt_s", 0.1);
  req.knob1 = root.number_or("knob1", 0.0);
  req.knob2 = root.number_or("knob2", 0.0);
  req.knob3 = root.number_or("knob3", 0.0);
  req.knob4 = root.number_or("knob4", 0.0);
  req.seed = static_cast<unsigned>(root.number_or("seed", 1.0));
  require(!req.stage.empty(), "process stage is required");
  require(req.duration_s > 0.0 && req.duration_s <= 800.0, "process duration out of range");
  require(req.dt_s > 0.0 && req.dt_s <= 5.0, "process dt out of range");
  return req;
}

ProcessResult run_process(const ProcessRequest& req) {
  if (req.stage == "campaign") return campaign(req);
  if (req.stage == "boiloff") return boiloff(req);
  if (req.stage == "rendezvous") return rendezvous(req);
  if (req.stage == "docking") return docking(req);
  if (req.stage == "coupling") return coupling(req);
  if (req.stage == "settling") return settling(req);
  if (req.stage == "pmd") return pmd(req);
  if (req.stage == "gauging") return gauging(req);
  if (req.stage == "pressure") return pressurize(req);
  if (req.stage == "chill_line") return chill_line(req);
  if (req.stage == "chv") return chv(req);
  if (req.stage == "receiver") return fill_receiver(req);
  if (req.stage == "stop") return stop_transfer(req);
  if (req.stage == "purge") return purge(req);
  if (req.stage == "fault") return fault(req);
  throw InputError("unknown process stage: " + req.stage);
}

std::string process_result_json(const ProcessResult& result) {
  std::ostringstream os;
  os.precision(8);
  os << "{\"engine\":\"process\",\"stage\":\"" << result.stage << "\",";
  os << "\"metric_a\":" << result.metric_a << ",";
  os << "\"metric_b\":" << result.metric_b << ",";
  os << "\"metric_c\":" << result.metric_c << ",";
  os << "\"flag\":" << (result.flag ? "true" : "false") << ",";
  os << "\"label_primary\":\"" << result.label_primary << "\",";
  os << "\"label_secondary\":\"" << result.label_secondary << "\",";
  os << "\"notes\":\"" << result.notes << "\",";
  os << "\"samples\":[";
  for (size_t i = 0; i < result.samples.size(); ++i) {
    const auto& s = result.samples[i];
    if (i) os << ",";
    os << "{\"t_s\":" << s.t_s << ",\"primary\":" << s.primary << ",\"secondary\":" << s.secondary
       << ",\"tertiary\":" << s.tertiary << "}";
  }
  os << "]}";
  return os.str();
}

}  // namespace slosh
