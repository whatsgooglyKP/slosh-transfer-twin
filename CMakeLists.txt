cmake_minimum_required(VERSION 3.16)
project(slosh_transfer_twin VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(SLOSH_BUILD_TESTS "Build C++ tests" ON)
option(SLOSH_BUILD_PYTHON "Build pybind11 module" ON)
option(SLOSH_ENABLE_SANITIZERS "Enable ASan/UBSan" OFF)
option(SLOSH_WARNINGS_AS_ERRORS "Treat warnings as errors" ON)

add_library(slosh_warnings INTERFACE)
target_compile_options(slosh_warnings INTERFACE
  $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic -Wshadow>
)
if(SLOSH_WARNINGS_AS_ERRORS)
  target_compile_options(slosh_warnings INTERFACE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Werror>
  )
endif()

set(CMAKE_POSITION_INDEPENDENT_CODE ON)

add_library(slosh_core
  core/src/fluids.cpp
  core/src/params.cpp
  core/src/dynamics.cpp
  core/src/integrator.cpp
  core/src/control.cpp
  core/src/simulation.cpp
  core/src/json.cpp
  core/src/json_io.cpp
  core/src/process.cpp
)
target_include_directories(slosh_core PUBLIC core/include)
target_link_libraries(slosh_core PUBLIC slosh_warnings)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
target_link_libraries(slosh_core PUBLIC Eigen3::Eigen)

if(SLOSH_ENABLE_SANITIZERS)
  target_compile_options(slosh_core PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(slosh_core PUBLIC -fsanitize=address,undefined)
endif()

if(SLOSH_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(slosh_tests
    tests/cpp/test_params.cpp
    tests/cpp/test_dynamics.cpp
    tests/cpp/test_control.cpp
    tests/cpp/test_simulation.cpp
    tests/cpp/test_process.cpp
  )
  target_link_libraries(slosh_tests PRIVATE slosh_core GTest::gtest GTest::gtest_main)
  if(SLOSH_ENABLE_SANITIZERS)
    target_compile_options(slosh_tests PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(slosh_tests PRIVATE -fsanitize=address,undefined)
  endif()
  add_test(NAME slosh_tests COMMAND slosh_tests)
endif()

add_executable(slosh_cli core/src/cli_main.cpp)
target_link_libraries(slosh_cli PRIVATE slosh_core)

if(SLOSH_BUILD_PYTHON)
  find_package(pybind11 REQUIRED)
  pybind11_add_module(slosh_py bindings/python_module.cpp)
  target_link_libraries(slosh_py PRIVATE slosh_core)
  set_target_properties(slosh_py PROPERTIES OUTPUT_NAME slosh_py)
endif()
