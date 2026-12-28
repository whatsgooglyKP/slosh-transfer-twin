#include <iostream>
#include <string>

#include "slosh/json_io.hpp"
#include "slosh/process.hpp"

int main() {
  std::string json;
  std::string line;
  while (std::getline(std::cin, line)) {
    json += line;
  }
  try {
    if (slosh::json_is_process(json)) {
      const slosh::ProcessRequest request = slosh::process_request_from_json(json);
      std::cout << slosh::process_result_json(slosh::run_process(request)) << "\n";
    } else {
      const slosh::SimRequest request = slosh::request_from_flat_json(json);
      std::cout << slosh::simulation_result_json(slosh::run_simulation(request)) << "\n";
    }
    return 0;
  } catch (const std::exception& ex) {
    std::cerr << ex.what() << "\n";
    return 2;
  }
}
