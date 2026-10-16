# This machine has an older, manually installed spdlog in /usr/local/include.
# Gazebo links the distro spdlog/fmt libraries, so its camera plugin must use
# the matching distro headers instead of the earlier /usr/local search result.
# Pass this file as CMAKE_PROJECT_INCLUDE when reconfiguring PX4 SITL.
if(PROJECT_NAME STREQUAL "GstCameraSystem" AND
   EXISTS "/usr/local/include/spdlog/common.h" AND
   EXISTS "/usr/include/spdlog/common.h")
  set(_spdlog_overlay "${CMAKE_CURRENT_BINARY_DIR}/system_spdlog_include")
  file(MAKE_DIRECTORY "${_spdlog_overlay}")
  if(NOT EXISTS "${_spdlog_overlay}/spdlog/common.h")
    file(CREATE_LINK "/usr/include/spdlog" "${_spdlog_overlay}/spdlog"
         SYMBOLIC RESULT _spdlog_link_result)
    if(NOT _spdlog_link_result STREQUAL "0")
      message(FATAL_ERROR "Could not select distro spdlog headers: ${_spdlog_link_result}")
    endif()
  endif()
  include_directories(BEFORE "${_spdlog_overlay}")
endif()
