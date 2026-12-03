#pragma once

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>
#include <string>

namespace tele_arm_driver {

inline std::string DefaultZeroCalibrationFile(
    const std::string& _config_dir = {}) {
  if (!_config_dir.empty()) {
    const auto custom =
        (std::filesystem::path(_config_dir) / "zero_calibration.yaml").string();
    if (std::filesystem::is_regular_file(custom)) return custom;
  }
  const std::string source_file = TELE_ARM_ZERO_CALIBRATION_FILE;
  if (std::filesystem::is_regular_file(source_file)) return source_file;
  return ament_index_cpp::get_package_share_directory("tele_arm_driver") +
         "/config/zero_calibration.yaml";
}

}  // namespace tele_arm_driver
