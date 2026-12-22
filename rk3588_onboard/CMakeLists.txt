cmake_minimum_required(VERSION 3.16)
project(rk3588_onboard LANGUAGES C CXX)

# 板载运行程序的共用构建入口，由开发主机调用。
# 本机构建生成 onboard_runtime，CTest 在主机上验证回放、串口和视觉等链路。
# 同机 PX4/Gazebo 闭环由 sitl.launch.py（guidance_backend:=onboard）
# 启动主机版 onboard_runtime。tools/build_runtime.sh 也使用本文件
# 交叉编译同一目标，产出部署到 RK3588 的 onboard_runtime_aarch64。

# MAVLink 使用外部生成的 C 头文件，路径可通过 -DMAVLINK_HEADERS 覆盖。
# 接口目标集中传递本项目头文件、MAVLink 搜索路径和 C++17 要求。
# SYSTEM 将外部生成头文件标记为系统头，减少第三方代码的编译告警。
set(MAVLINK_HEADERS "/home/lazzzy/Projects/mavlink/out" CACHE PATH "Generated MAVLink headers")
add_library(onboard_mavlink INTERFACE)
target_compile_features(onboard_mavlink INTERFACE cxx_std_17)
target_include_directories(onboard_mavlink INTERFACE include)
target_include_directories(onboard_mavlink SYSTEM INTERFACE "${MAVLINK_HEADERS}")
# 共享 C++ 核心提供制导算法、运行时接口与独立回放程序 bog_replay。
add_subdirectory(../bearing_only_guidance_core core)

# MAVLink 编解码回归，同时在本目录启用 CTest 注册。
add_executable(test_mavlink test/test_mavlink.cpp)
target_link_libraries(test_mavlink PRIVATE onboard_mavlink bearing_only_guidance_core)
enable_testing()
add_test(NAME mavlink_codec COMMAND test_mavlink)

# 统一运行程序。runtime.cpp 提供运行入口，communication.c 提供串口通信。
# 链接 MAVLink、共享核心、核心运行时接口和平台线程库。
find_package(Threads REQUIRED)
add_executable(onboard_runtime src/runtime.cpp src/communication.c)

# 在 CMake 配置阶段读取 Git 修订标识，编译进运行程序以便追溯。
execute_process(COMMAND git describe --always --dirty --abbrev=12
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  OUTPUT_VARIABLE ONBOARD_REVISION OUTPUT_STRIP_TRAILING_WHITESPACE)
target_compile_definitions(onboard_runtime PRIVATE ONBOARD_BUILD_REVISION="${ONBOARD_REVISION}")
target_link_libraries(onboard_runtime PRIVATE onboard_mavlink bearing_only_guidance_core runtime Threads::Threads)

# 回放与命令行回归。Python 驱动编译后的程序，比较板载回放与 bog_replay 的结果。
# TARGET_FILE 由 CMake 解析为本次构建的可执行文件路径。
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME onboard_end_to_end COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_runtime.py $<TARGET_FILE:onboard_runtime> $<TARGET_FILE:bog_replay>)

# 时间相关测试分两层。C++ 测时钟映射契约，CLI 测离线时间查询、
# MAVLink 报文检查、输入错误和退出状态。
add_executable(test_time test/test_time.cpp)
target_link_libraries(test_time PRIVATE onboard_mavlink bearing_only_guidance_core runtime)
add_test(NAME onboard_time_contract COMMAND test_time)
add_test(NAME onboard_time_cli COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_time_cli.py $<TARGET_FILE:onboard_runtime>)
add_test(NAME onboard_inspect_cli COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_inspect_cli.py $<TARGET_FILE:onboard_runtime>)
# 串口集成测试通过主机伪终端（PTY）模拟对端。统一从仓库根目录运行，
# 覆盖探测、遥测、异常、采样配置及时间同步，单组最多运行 240 秒。
foreach(suite probe faults time_pipeline)
  add_test(NAME serial_${suite} COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_${suite}.py)
  set_tests_properties(serial_${suite} PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/.. TIMEOUT 240)
endforeach()

# 默认 MAVLink 检测通过 PTY 验证实时摘要和故障判定。
add_test(NAME serial_live_pipeline COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_time_pipeline.py --live)
set_tests_properties(serial_live_pipeline PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/.. TIMEOUT 60)

add_test(NAME mavlink_health_already_target
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_time_pipeline.py --already-target)
set_tests_properties(mavlink_health_already_target PROPERTIES TIMEOUT 45)
add_test(NAME mavlink_health_no_logs
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_time_pipeline.py --no-logs)
set_tests_properties(mavlink_health_no_logs PROPERTIES TIMEOUT 45)
foreach(fault timesync_invalid odometry_stale invalid_odometry disconnect interrupt restore)
  add_test(NAME mavlink_health_${fault}
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_time_pipeline.py --health-fault ${fault})
  set_tests_properties(mavlink_health_${fault} PROPERTIES TIMEOUT 45)
endforeach()

# 离线分析回归验证高接收频率下仍能发现重复帧和缺帧。
add_test(NAME profile_analysis COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_profile_analysis.py)

# 控制运行时契约将诊断写入构建目录；串口集成测试用 PTY 驱动真实收发循环。
add_executable(test_control test/test_control.cpp)
target_link_libraries(test_control PRIVATE onboard_mavlink bearing_only_guidance_core runtime Threads::Threads)
add_test(NAME onboard_control_contract COMMAND test_control ${CMAKE_CURRENT_BINARY_DIR}/control-test.jsonl)
add_test(NAME serial_control_pipeline COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_control_pipeline.py)
set_tests_properties(serial_control_pipeline PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/.. TIMEOUT 90)
add_test(NAME serial_control_diagnostic COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/test/test_control_diagnostic.py $<TARGET_FILE:onboard_runtime>)
set_tests_properties(serial_control_diagnostic PROPERTIES TIMEOUT 35)
# 串口写入故障通过 LD_PRELOAD 加载测试共享库注入，仅在本机 Linux 构建时注册。
# CMAKE_DL_LIBS 提供测试库所需的动态链接接口。
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND NOT CMAKE_CROSSCOMPILING)
  add_library(test_control_transport_fault SHARED test/control_transport_fault.c)
  target_link_libraries(test_control_transport_fault PRIVATE ${CMAKE_DL_LIBS})
  add_test(NAME serial_control_transport_fault COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_control_transport_fault.py
    $<TARGET_FILE:onboard_runtime> $<TARGET_FILE:test_control_transport_fault>)
  set_tests_properties(serial_control_transport_fault PROPERTIES TIMEOUT 45)
endif()

# 两套时间流水线测试按时间戳生成产物目录，串行执行以避免目录冲突。
set_tests_properties(serial_time_pipeline serial_live_pipeline PROPERTIES RUN_SERIAL TRUE)

# 视觉测试覆盖报文协议、本机 UDP 接收、视觉到控制的完整链路及离线报告。
# 各组独立设置超时，传输测试使用本机回环和 PTY。
add_executable(test_vision test/test_vision.cpp)
target_link_libraries(test_vision PRIVATE onboard_mavlink bearing_only_guidance_core runtime)
add_test(NAME onboard_vision_protocol COMMAND test_vision)
add_test(NAME onboard_vision_udp COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vision_udp.py)
set_tests_properties(onboard_vision_udp PROPERTIES TIMEOUT 20)
add_test(NAME onboard_vision_control_pipeline COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vision_control_pipeline.py)
add_test(NAME onboard_vision_center_pipeline COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vision_control_pipeline.py center)
set_tests_properties(onboard_vision_control_pipeline onboard_vision_center_pipeline PROPERTIES TIMEOUT 50)
add_test(NAME onboard_vision_control_report COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_vision_control_report.py)
set_tests_properties(onboard_vision_control_report PROPERTIES TIMEOUT 90)

# 离线验收报告回归检查证据缺失、损坏或相互矛盾时能否正确判定。
add_test(NAME onboard_stability_report COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_stability_report.py)
add_test(NAME onboard_control_report COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_control_report.py)
