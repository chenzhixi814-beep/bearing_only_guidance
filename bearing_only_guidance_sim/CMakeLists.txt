cmake_minimum_required(VERSION 3.10)
project(bearing_only_guidance_sim)

find_package(Python3 REQUIRED COMPONENTS Interpreter)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(bearing_only_guidance_msgs REQUIRED)
add_library(guidance_truth_system SHARED src/truth_system.cpp)
target_compile_features(guidance_truth_system PUBLIC cxx_std_17)
target_link_libraries(guidance_truth_system gz-sim::gz-sim rclcpp::rclcpp
  ${rosgraph_msgs_TARGETS} ${std_msgs_TARGETS} ${bearing_only_guidance_msgs_TARGETS})
add_library(guidance_quadratic_drag SHARED src/quadratic_drag.cpp)
target_compile_features(guidance_quadratic_drag PUBLIC cxx_std_17)
target_link_libraries(guidance_quadratic_drag gz-sim::gz-sim)
install(TARGETS guidance_truth_system guidance_quadratic_drag LIBRARY DESTINATION lib)
install(DIRECTORY ../environment DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY models DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME}
  PATTERN "yolo_models" EXCLUDE)
# Remove superseded installed entry points when updating an existing prefix.
install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/parameter_baselines/custom_drone.yaml\" \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/parameter_baseline.py\")")
install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)
install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/guidance_node.py\" \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/los_estimator.py\" \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/pn_math.py\" \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/attitude_conversion.py\" \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/los_estimator_core.py\")")
install(DIRECTORY third_party DESTINATION share/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)


find_package(bearing_only_guidance_core REQUIRED COMPONENTS runtime)
find_package(px4_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
add_executable(core_nodes src/core_nodes.cpp)
target_link_libraries(core_nodes PRIVATE bearing_only_guidance_core::runtime nlohmann_json::nlohmann_json
  rclcpp::rclcpp ${bearing_only_guidance_msgs_TARGETS} ${px4_msgs_TARGETS} ${geometry_msgs_TARGETS} ${std_msgs_TARGETS})
install(TARGETS core_nodes RUNTIME DESTINATION lib/${PROJECT_NAME})

# Capture both algorithm source identity and the actual native executable.
set(BUILD_PROVENANCE_FILE "${CMAKE_CURRENT_BINARY_DIR}/build_provenance.json")
add_custom_target(build_provenance ALL
  COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_build_provenance.py"
    --source-root "${CMAKE_CURRENT_SOURCE_DIR}/.."
    --package-root "${CMAKE_CURRENT_SOURCE_DIR}"
    --output "${BUILD_PROVENANCE_FILE}"
    --plugin "$<TARGET_FILE:guidance_truth_system>"
    --drag-plugin "$<TARGET_FILE:guidance_quadratic_drag>"
    --core-node "$<TARGET_FILE:core_nodes>"
  DEPENDS guidance_truth_system guidance_quadratic_drag core_nodes
    "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_build_provenance.py"
  VERBATIM
)
install(FILES "${BUILD_PROVENANCE_FILE}" DESTINATION share/${PROJECT_NAME})
install(CODE
  "execute_process(COMMAND \"${Python3_EXECUTABLE}\" \"${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_build_provenance.py\" --source-root \"${CMAKE_CURRENT_SOURCE_DIR}/..\" --package-root \"${CMAKE_CURRENT_SOURCE_DIR}\" --output \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/build_provenance.json\" --plugin \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/libguidance_truth_system.so\" --drag-plugin \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/libguidance_quadratic_drag.so\" --core-node \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/bearing_only_guidance_sim/core_nodes\" RESULT_VARIABLE provenance_result)\nif(NOT provenance_result EQUAL 0)\n  message(FATAL_ERROR \"Failed to write installed build provenance\")\nendif()"
)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_vehicle_parameters test/test_vehicle_parameters.py)
  ament_add_pytest_test(test_custom_airframe_install test/test_custom_airframe_install.py)
  ament_add_pytest_test(test_session_recording test/test_session_recording.py)
  ament_add_pytest_test(test_configuration_contract test/test_configuration_contract.py)
  ament_add_pytest_test(test_camera_geometry test/test_camera_geometry.py)
  ament_add_pytest_test(test_guidance_core test/test_guidance_core.py)
  ament_add_pytest_test(test_resolved_core_config test/test_resolved_core_config.py)
  ament_add_pytest_test(test_vehicle_performance test/test_vehicle_performance.py)
  ament_add_pytest_test(test_vehicle_identity test/test_vehicle_identity.py)
  ament_add_pytest_test(test_vehicle_bounds test/test_vehicle_bounds.py)
  ament_add_pytest_test(test_execution_mapping test/test_execution_mapping.py)
  ament_add_pytest_test(test_camera_fov_overlay test/test_camera_fov_overlay.py)
  ament_add_pytest_test(test_camera_up test/test_camera_up.py)
  ament_add_pytest_test(test_target_drone_trajectory test/test_target_drone_trajectory.py)
  ament_add_pytest_test(test_gazebo_integration test/test_gazebo_integration.py TIMEOUT 600)
  ament_add_pytest_test(test_sitl_acceptance test/test_sitl_acceptance.py TIMEOUT 900)
  ament_add_pytest_test(test_single_target test/test_single_target.py)
  ament_add_pytest_test(test_target_config test/test_target_config.py)
  ament_add_pytest_test(test_sim_truth test/test_sim_truth.py)
  ament_add_pytest_test(test_runtime test/test_runtime.py)
  ament_add_pytest_test(test_px4_terminal test/test_px4_terminal.py TIMEOUT 180)
  ament_add_pytest_test(test_px4_log_filter test/test_px4_log_filter.py TIMEOUT 60)
  ament_add_pytest_test(test_startup test/test_startup.py TIMEOUT 60)
  ament_add_pytest_test(test_vision_v1 test/test_vision_v1.py TIMEOUT 60)
  ament_add_pytest_test(test_los_estimator_config test/test_los_estimator_config.py)
  ament_add_pytest_test(test_core_nodes test/test_core_nodes.py TIMEOUT 60)
  ament_add_pytest_test(test_backend_selection test/test_backend_selection.py TIMEOUT 60)
  ament_add_pytest_test(test_onboard_backend test/test_onboard_backend.py TIMEOUT 120)
  ament_add_pytest_test(test_session_evidence test/test_session_evidence.py TIMEOUT 60)
  ament_add_pytest_test(test_archive_performance_trial test/test_archive_performance_trial.py)
  ament_add_pytest_test(test_session_shutdown_race test/test_session_shutdown_race.py TIMEOUT 60)
  ament_add_pytest_test(test_environment_manifest test/test_environment_manifest.py)
  ament_add_pytest_test(test_aligned_evaluator test/test_aligned_evaluator.py)
  ament_add_pytest_test(test_plotting_probe test/test_plotting_probe.py)
  ament_add_pytest_test(test_plot_samples test/test_plot_samples.py)
  ament_add_pytest_test(test_pn_configuration test/test_pn_configuration.py)
  ament_add_pytest_test(test_landing_acceptance test/test_landing_acceptance.py)
  ament_add_pytest_test(test_trial_configuration test/test_trial_configuration.py)
  ament_add_pytest_test(test_world_system_loader test/test_world_system_loader.py)
endif()
ament_package()

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/static_constraints.py\")")

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/acceleration_tracking.py\")")

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/px4_mapping_monitor.py\")")

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/acceleration_interface_test.py\")")

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/measure_performance_response.py\")")

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/analyze_acceleration_tracking.py\")")

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/analyze_static_guidance.py\")")

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/audit_acceleration_drag.py\")")

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/analyze_tuning_campaign.py\")")

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/run_tuning_campaign.py\")")

# Legacy installed Python target system has no source or active model reference.
install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/target_drone_system.py\")")

install(CODE "file(REMOVE \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scripts/spawn_target.py\" \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/models/target_point/model.sdf\")")
