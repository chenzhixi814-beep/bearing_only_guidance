cmake_minimum_required(VERSION 3.16)
project(rk3588_onboard LANGUAGES C CXX)
set(MAVLINK_HEADERS "/home/lazzzy/Projects/mavlink/out" CACHE PATH "Generated MAVLink headers")
add_library(onboard_mavlink INTERFACE)
target_compile_features(onboard_mavlink INTERFACE cxx_std_17)
target_include_directories(onboard_mavlink INTERFACE include)
target_include_directories(onboard_mavlink SYSTEM INTERFACE "${MAVLINK_HEADERS}")
add_subdirectory(../bearing_only_guidance_core core)
add_executable(test_mavlink test/test_mavlink.cpp)
target_link_libraries(test_mavlink PRIVATE onboard_mavlink bearing_only_guidance_core)
enable_testing()
add_test(NAME mavlink_codec COMMAND test_mavlink)
find_package(Threads REQUIRED)
add_executable(onboard_runtime src/runtime.cpp src/communication.c)
execute_process(COMMAND git describe --always --dirty --abbrev=12
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  OUTPUT_VARIABLE ONBOARD_REVISION OUTPUT_STRIP_TRAILING_WHITESPACE)
target_compile_definitions(onboard_runtime PRIVATE ONBOARD_BUILD_REVISION="${ONBOARD_REVISION}")
target_link_libraries(onboard_runtime PRIVATE onboard_mavlink bearing_only_guidance_core runtime Threads::Threads)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME onboard_end_to_end COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_runtime.py $<TARGET_FILE:onboard_runtime> $<TARGET_FILE:bog_replay>)
add_executable(test_time test/test_time.cpp)
target_link_libraries(test_time PRIVATE onboard_mavlink bearing_only_guidance_core runtime)
add_test(NAME onboard_time_contract COMMAND test_time)
add_test(NAME onboard_time_cli COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_time_cli.py $<TARGET_FILE:onboard_runtime>)
add_test(NAME onboard_inspect_cli COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_inspect_cli.py $<TARGET_FILE:onboard_runtime>)


foreach(suite probe telemetry faults guidance_profile time_pipeline)
  add_test(NAME serial_${suite} COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_${suite}.py)
  set_tests_properties(serial_${suite} PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/.. TIMEOUT 240)
endforeach()

add_test(NAME serial_live_pipeline COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_time_pipeline.py --live)
set_tests_properties(serial_live_pipeline PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/.. TIMEOUT 60)

add_test(NAME profile_analysis COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_profile_analysis.py)

add_executable(test_control test/test_control.cpp)
target_link_libraries(test_control PRIVATE onboard_mavlink bearing_only_guidance_core runtime Threads::Threads)
add_test(NAME onboard_control_contract COMMAND test_control ${CMAKE_CURRENT_BINARY_DIR}/control-test.jsonl)
add_test(NAME serial_control_pipeline COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_control_pipeline.py)
set_tests_properties(serial_control_pipeline PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/.. TIMEOUT 90)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND NOT CMAKE_CROSSCOMPILING)
  add_library(test_control_transport_fault SHARED test/control_transport_fault.c)
  target_link_libraries(test_control_transport_fault PRIVATE ${CMAKE_DL_LIBS})
  add_test(NAME serial_control_transport_fault COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_control_transport_fault.py
    $<TARGET_FILE:onboard_runtime> $<TARGET_FILE:test_control_transport_fault>)
  set_tests_properties(serial_control_transport_fault PROPERTIES TIMEOUT 45)
endif()

# These two suites use the same time-stamped artifact naming scheme.
set_tests_properties(serial_time_pipeline serial_live_pipeline PROPERTIES RUN_SERIAL TRUE)

add_executable(test_vision test/test_vision.cpp)
target_link_libraries(test_vision PRIVATE onboard_mavlink bearing_only_guidance_core runtime)
add_test(NAME onboard_vision_protocol COMMAND test_vision)
add_test(NAME onboard_vision_udp COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vision_udp.py)
set_tests_properties(onboard_vision_udp PROPERTIES TIMEOUT 20)
add_test(NAME onboard_vision_control_pipeline COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vision_control_pipeline.py)
set_tests_properties(onboard_vision_control_pipeline PROPERTIES TIMEOUT 50)
add_test(NAME onboard_vision_control_report COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vision_control_report.py)
set_tests_properties(onboard_vision_control_report PROPERTIES TIMEOUT 90)

add_test(NAME onboard_stability_report COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_stability_report.py)
add_test(NAME onboard_control_report COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_control_report.py)
