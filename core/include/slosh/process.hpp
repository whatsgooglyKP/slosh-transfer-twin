#pragma once

#include <string>
#include <vector>

namespace slosh {

// Lumped process models for transfer stages that are not the pendulum dynamics
// core. Every coefficient that is not taken from a cited public source is a
// representative assumption and is labeled as such in the scenario text.
struct ProcessSample {
  double t_s = 0.0;
  double primary = 0.0;
  double secondary = 0.0;
  double tertiary = 0.0;
};

struct ProcessResult {
  std::string stage;
  std::vector<ProcessSample> samples;
  double metric_a = 0.0;
  double metric_b = 0.0;
  double metric_c = 0.0;
  bool flag = false;
  std::string label_primary;
  std::string label_secondary;
  std::string notes;
};

struct ProcessRequest {
  std::string stage;
  double duration_s = 10.0;
  double dt_s = 0.1;
  // Generic knobs reused by stage models. Unused knobs are ignored.
  double knob1 = 0.0;
  double knob2 = 0.0;
  double knob3 = 0.0;
  double knob4 = 0.0;
  unsigned seed = 1;
};

ProcessResult run_process(const ProcessRequest& request);
std::string process_result_json(const ProcessResult& result);
ProcessRequest process_request_from_json(const std::string& json);
bool json_is_process(const std::string& json);

}  // namespace slosh
