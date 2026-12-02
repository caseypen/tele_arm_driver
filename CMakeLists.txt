cmake_minimum_required(VERSION 3.8)
project(tele_arm_driver VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Preserve the flags used by the hardware-validated build.
set(CMAKE_C_FLAGS "-pthread -std=gnu99")
set(CMAKE_CXX_FLAGS_DEBUG "$ENV{CXXFLAGS} -O0 -Wall -Wno-comment -Wno-deprecated-declarations -g -ggdb")
set(CMAKE_CXX_FLAGS_RELEASE "$ENV{CXXFLAGS} -O2 -Wall -Wno-sign-compare -Wno-unused -Wno-comment -Wno-deprecated-declarations -g -pthread")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_definitions(-D_GNU_SOURCE)
configure_file(
  ${PROJECT_SOURCE_DIR}/version.h.in
  ${PROJECT_BINARY_DIR}/include/utils/version.h
  @ONLY
)

# Build the CAN library from its deployed source tree.
set(DAMIAO_CANBUS_DIR "$ENV{HOME}/library/damiao_canbus" CACHE PATH
    "Path to the damiao_canbus source tree")
if(NOT EXISTS "${DAMIAO_CANBUS_DIR}/CMakeLists.txt")
  message(FATAL_ERROR
      "damiao_canbus source not found at ${DAMIAO_CANBUS_DIR}. "
      "Configure with -DDAMIAO_CANBUS_DIR=/path/to/damiao_canbus")
endif()
add_subdirectory(
  "${DAMIAO_CANBUS_DIR}"
  ${CMAKE_BINARY_DIR}/damiao_canbus
  EXCLUDE_FROM_ALL
)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tele_arm_msgs REQUIRED)

find_package(PkgConfig REQUIRED)
find_package(yaml-cpp REQUIRED)
pkg_check_modules(FMT REQUIRED fmt)

include_directories(
  ${PROJECT_BINARY_DIR}/include
  ${PROJECT_SOURCE_DIR}/include
  ${YAML_CPP_INCLUDE_DIRS}
)

add_library(tele_arm_core STATIC
  src/params/arm_param.cc
  src/params/can_param.cc
  src/params/motion_param.cc
  src/params/params_factory.cc
  src/task/arm_driver_task.cc
  src/task/motor_feedback.cc
  src/task/control_interface.cc
  src/task/driver_manager.cc
  src/task/periodic_task.cc
)

ament_target_dependencies(tele_arm_core
  rclcpp
  std_msgs
  std_srvs
  tele_arm_msgs
)

target_link_libraries(tele_arm_core
  ${YAML_CPP_LIBRARIES}
  damiao_canbus
)

add_executable(tele_arm_driver app/driver_manager_node.cc)

ament_target_dependencies(tele_arm_driver
  ament_index_cpp
  rclcpp
  tele_arm_msgs
)

target_link_libraries(tele_arm_driver
  tele_arm_core
  ${FMT_LIBRARIES}
)

add_executable(check_driver_config app/check_config.cc)
target_link_libraries(check_driver_config tele_arm_core ${FMT_LIBRARIES})
ament_target_dependencies(check_driver_config rclcpp tele_arm_msgs)

# Standalone collision-based zero calibration tool.  This executable owns the
# configured CAN buses while it runs; do not run tele_arm_driver
# concurrently.
add_executable(zero_calibration_node app/zero_calibration_node.cc)
foreach(target IN ITEMS tele_arm_driver zero_calibration_node)
  target_compile_definitions(${target} PRIVATE
    TELE_ARM_ZERO_CALIBRATION_FILE="${PROJECT_SOURCE_DIR}/config/zero_calibration.yaml"
  )
endforeach()
ament_target_dependencies(zero_calibration_node
  ament_index_cpp
  rclcpp
)
target_link_libraries(zero_calibration_node
  tele_arm_core
  ${YAML_CPP_LIBRARIES}
  damiao_canbus
  ${FMT_LIBRARIES}
)
# Installed executables live in lib/tele_arm_driver while the bundled CAN
# shared library lives one directory above, in lib.
set_target_properties(tele_arm_driver check_driver_config zero_calibration_node PROPERTIES
  INSTALL_RPATH "$ORIGIN/.."
)

# The vendored damiao_canbus subdirectory declares its own project(), so its
# install() rules are not aggregated into this package's install manifest.
# Install its shared library here so it is discoverable at runtime.
install(TARGETS damiao_canbus
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib
)

install(TARGETS tele_arm_driver check_driver_config zero_calibration_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES launch/start_driver.launch.py launch/hardware_control.launch.py
  DESTINATION share/${PROJECT_NAME}/launch
)

install(PROGRAMS
  scripts/setup_can_auto.sh
  scripts/setup_rk3588_system.sh
  scripts/tele_arm_control_gui.py
  scripts/tele_arm_mit_tuning_gui.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/set_motor_zero.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME test_set_motor_zero.py
)

install(FILES scripts/mit_trial_data.py scripts/mit_step.py DESTINATION lib/${PROJECT_NAME})
install(FILES docs/maintenance.md docs/mit_tuning.md docs/rk3588_system_setup.md DESTINATION share/${PROJECT_NAME}/docs)

install(DIRECTORY scripts/icons
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_gtest(test_motor_feedback test/test_motor_feedback.cc src/task/motor_feedback.cc)
  ament_target_dependencies(test_motor_feedback tele_arm_msgs)
  add_test(NAME mit_trial_data COMMAND "${Python3_EXECUTABLE}" -B
    "${CMAKE_CURRENT_SOURCE_DIR}/test/test_mit_trial_data.py")
  add_test(NAME mit_live COMMAND "${Python3_EXECUTABLE}" -B
    "${CMAKE_CURRENT_SOURCE_DIR}/test/test_mit_live.py")
  add_test(NAME protocol_config COMMAND "${Python3_EXECUTABLE}" -B
    "${CMAKE_CURRENT_SOURCE_DIR}/test/test_protocol_config.py"
    "$<TARGET_FILE:check_driver_config>" "${CMAKE_CURRENT_SOURCE_DIR}/config")
endif()

install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_package()
