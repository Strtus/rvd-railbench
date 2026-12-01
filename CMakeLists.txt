cmake_minimum_required(VERSION 3.16)
project(rvd_railbench VERSION 0.8.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
include(CTest)
option(RVD_SIMULATION_ONLY "Disable physical hardware execution" ON)
option(RVD_WINDOWS_TIMER "Request 1 ms Windows timer resolution" ON)
set(ONNXRUNTIME_ROOT "" CACHE PATH "ONNX Runtime package root (include/, lib/)")
set(_ort_default OFF)
if(ONNXRUNTIME_ROOT)
  set(_ort_default ON)
endif()
option(RVD_ENABLE_ONNX "Enable optional ONNX Runtime backend" ${_ort_default})
if(NOT RVD_SIMULATION_ONLY)
  message(FATAL_ERROR "Hardware drivers and interlocks are not implemented; use RVD_SIMULATION_ONLY=ON")
endif()

add_library(rvd_build_options INTERFACE)
target_compile_features(rvd_build_options INTERFACE cxx_std_17)
set(CMAKE_CXX_EXTENSIONS OFF)
# Keep the original arithmetic order, including in downstream controller adapters.
if(MSVC)
  target_compile_options(rvd_build_options INTERFACE /fp:precise /W4 /utf-8)
else()
  target_compile_options(rvd_build_options INTERFACE -fno-fast-math -ffp-contract=off -Wall -Wextra -Wpedantic)
endif()

add_library(pfcr_core src/pfcr_controller.cpp src/policy_builtin.cpp src/policy_onnx.cpp)
add_library(rvd::pfcr ALIAS pfcr_core)
target_include_directories(pfcr_core PUBLIC include)
target_link_libraries(pfcr_core PUBLIC rvd_build_options)
if(RVD_ENABLE_ONNX)
  find_path(ONNXRUNTIME_INCLUDE onnxruntime_cxx_api.h PATHS "${ONNXRUNTIME_ROOT}/include" NO_DEFAULT_PATH)
  find_library(ONNXRUNTIME_LIB onnxruntime PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH)
  if(NOT ONNXRUNTIME_INCLUDE OR NOT ONNXRUNTIME_LIB)
    message(FATAL_ERROR "RVD_ENABLE_ONNX requires ONNXRUNTIME_ROOT with headers and library")
  endif()
  add_library(rvd_onnx UNKNOWN IMPORTED)
  set_target_properties(rvd_onnx PROPERTIES IMPORTED_LOCATION "${ONNXRUNTIME_LIB}"
    INTERFACE_INCLUDE_DIRECTORIES "${ONNXRUNTIME_INCLUDE}")
  target_compile_definitions(pfcr_core PUBLIC PFCR_WITH_ONNXRUNTIME)
  target_link_libraries(pfcr_core PUBLIC rvd_onnx)
endif()

add_library(rvd_runtime
  src/core/artifact.cpp
  src/control/pfcr_adapter.cpp
  src/simulation/rail_simulator.cpp
  src/runtime/runtime.cpp
  src/runtime/external.cpp
  src/runtime/external_peer.cpp
  src/runtime/experiment.cpp
  src/runtime/replay.cpp
  src/runtime/preview.cpp
  src/runtime/safety.cpp
  src/runtime/config.cpp
  src/runtime/options.cpp
  src/runtime/telemetry.cpp
  src/runtime/bridge.cpp
)
add_library(rvd::runtime ALIAS rvd_runtime)
if(WIN32)
  target_link_libraries(rvd_runtime PRIVATE ws2_32 shell32)
endif()
find_package(Git QUIET)
set(RVD_GIT_COMMIT "unknown")
set(RVD_GIT_DIRTY "unknown")
if(GIT_FOUND)
  execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse HEAD WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE _git_commit OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE _git_status)
  if(_git_status EQUAL 0)
    set(RVD_GIT_COMMIT "${_git_commit}")
  endif()
  execute_process(COMMAND ${GIT_EXECUTABLE} status --porcelain WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE _git_changes OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  if(NOT _git_status EQUAL 0)
    set(RVD_GIT_DIRTY "unknown")
  elseif(_git_changes)
    set(RVD_GIT_DIRTY "true")
  else()
    set(RVD_GIT_DIRTY "false")
  endif()
endif()
target_compile_definitions(rvd_runtime PRIVATE RVD_GIT_COMMIT="${RVD_GIT_COMMIT}" RVD_GIT_DIRTY="${RVD_GIT_DIRTY}")
add_executable(rail_replay apps/rail_replay.cpp)
target_link_libraries(rail_replay PRIVATE rvd_runtime)
target_link_libraries(rvd_runtime PUBLIC pfcr_core)
add_executable(rail_main apps/rail_main.cpp)
target_link_libraries(rail_main PRIVATE rvd_runtime)
if(WIN32 AND RVD_WINDOWS_TIMER)
  target_compile_definitions(rail_main PRIVATE RVD_WINDOWS_TIMER)
  target_link_libraries(rail_main PRIVATE winmm)
endif()

# Python wheel (scikit-build-core): simulator, policy artifacts and configurations under rvdlab/runtime.
if(SKBUILD)
  if(MINGW)
    target_link_options(rail_main PRIVATE -static)
    target_link_options(rail_replay PRIVATE -static)
  endif()
  install(TARGETS rail_main rail_replay RUNTIME DESTINATION bin)
  install(DIRECTORY configs/ DESTINATION configs)
  install(DIRECTORY policies/ DESTINATION policies)
  install(FILES
    examples/simulink/rail-demo.ini
    examples/simulink/rvdlab_external_demo.slx
    examples/simulink/run_rvdlab_simulink_demo.m
    examples/simulink/RvdLabExternalIO.m
    examples/simulink/RvdLabHillDynamics.m
    DESTINATION examples/simulink)
  install(FILES
    examples/portability/README.md
    examples/portability/run_approach.py
    examples/portability/controller.py
    examples/portability/parameters.json
    examples/portability/score_approach.py
    examples/portability/x.ini
    examples/portability/x.axes.json
    examples/portability/x-node.json
    examples/portability/xy.ini
    examples/portability/xy.axes.json
    examples/portability/xy-node.json
    examples/portability/xy-coordinated-node.json
    examples/portability/xy-corexy-node.json
    DESTINATION examples/portability)
  if(RVD_SIMULATION_ONLY)
    set(RVD_RUNTIME_SIMULATION_ONLY true)
  else()
    set(RVD_RUNTIME_SIMULATION_ONLY false)
  endif()
  set(RVD_RUNTIME_BUILD_TYPE "${CMAKE_BUILD_TYPE}")
  if(NOT RVD_RUNTIME_BUILD_TYPE)
    set(RVD_RUNTIME_BUILD_TYPE Release)  # multi-config generators: wheels are built with --config Release
  endif()
  configure_file(tui/runtime.json.in runtime.json @ONLY)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/runtime.json" DESTINATION .)
endif()

if(BUILD_TESTING)
  add_executable(golden_test tests/golden_test.cpp)
  target_link_libraries(golden_test PRIVATE pfcr_core)
  foreach(model IDSS_PFCR-DQP_s49_step10240000 E_PFCR-DQP_s41_step5120000)
    add_test(NAME golden_builtin_${model} COMMAND golden_test ${CMAKE_CURRENT_SOURCE_DIR} ${model})
    set_tests_properties(golden_builtin_${model} PROPERTIES LABELS "regression" TIMEOUT 120)
    if(RVD_ENABLE_ONNX)
      add_test(NAME golden_onnx_${model} COMMAND golden_test ${CMAKE_CURRENT_SOURCE_DIR} ${model} --onnx)
      set_tests_properties(golden_onnx_${model} PROPERTIES LABELS "regression;onnx" TIMEOUT 120)
    endif()
  endforeach()
endif()

if(BUILD_TESTING)
  function(rvd_test name category source)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE rvd_runtime)
    target_include_directories(${name} PRIVATE tests)
    add_test(NAME ${name} COMMAND ${name} ${CMAKE_CURRENT_SOURCE_DIR})
    set_tests_properties(${name} PROPERTIES LABELS "${category}" TIMEOUT 120)
  endfunction()
  find_package(Python3 3.9 COMPONENTS Interpreter REQUIRED)
  add_test(NAME protected_inputs COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/regression/protected_inputs_test.py ${CMAKE_CURRENT_SOURCE_DIR})
  set_tests_properties(protected_inputs PROPERTIES LABELS "regression" TIMEOUT 30)
  add_test(NAME runtime_integration COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/integration/runtime_test.py
    $<TARGET_FILE:rail_main> $<TARGET_FILE:rail_replay> ${CMAKE_CURRENT_SOURCE_DIR} ${RVD_ENABLE_ONNX})
  set_tests_properties(runtime_integration PROPERTIES LABELS "integration;faults;regression" TIMEOUT 120)
  add_test(NAME bridge_integration COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/integration/bridge_test.py $<TARGET_FILE:rail_main> ${CMAKE_CURRENT_SOURCE_DIR})
  set_tests_properties(bridge_integration PROPERTIES LABELS "integration;faults" TIMEOUT 120)
  add_test(NAME external_integration COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/integration/external_test.py
    $<TARGET_FILE:rail_main> $<TARGET_FILE:rail_replay> ${CMAKE_CURRENT_SOURCE_DIR})
  set_tests_properties(external_integration PROPERTIES LABELS "integration;faults" TIMEOUT 120)
  rvd_test(safety_time_test faults tests/faults/safety_time_test.cpp)
  rvd_test(simulation_test "unit;faults" tests/faults/simulation_test.cpp)
  rvd_test(controller_artifact_test unit tests/unit/controller_artifact_test.cpp)
  rvd_test(frames_config_test unit tests/unit/frames_config_test.cpp)
endif()

if(RVD_ENABLE_ONNX AND WIN32)
  file(GLOB ORT_DLLS "${ONNXRUNTIME_ROOT}/lib/*.dll")
  foreach(t rail_main rail_replay golden_test safety_time_test simulation_test controller_artifact_test frames_config_test)
    if(TARGET ${t})
      foreach(dll ${ORT_DLLS})
        add_custom_command(TARGET ${t} POST_BUILD COMMAND ${CMAKE_COMMAND} -E copy_if_different
          "${dll}" $<TARGET_FILE_DIR:${t}>)
      endforeach()
    endif()
  endforeach()
endif()
