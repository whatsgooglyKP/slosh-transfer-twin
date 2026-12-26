#include <string>

#include <emscripten/emscripten.h>

#include "slosh/json_io.hpp"
#include "slosh/process.hpp"

extern "C" {

EMSCRIPTEN_KEEPALIVE
const char* slosh_run_json(const char* request_json) {
  static std::string last;
  try {
    const std::string json = request_json ? request_json : "{}";
    if (slosh::json_is_process(json)) {
      last = slosh::process_result_json(slosh::run_process(slosh::process_request_from_json(json)));
    } else {
      const slosh::SimRequest request = slosh::request_from_flat_json(json);
      last = slosh::simulation_result_json(slosh::run_simulation(request));
    }
  } catch (const std::exception& ex) {
    last = std::string("{\"error\":\"") + ex.what() + "\"}";
  }
  return last.c_str();
}

}  // extern "C"
