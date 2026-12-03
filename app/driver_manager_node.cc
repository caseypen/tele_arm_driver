#include "params/params_factory.h"
#include "task/driver_manager.h"
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cerrno>
#include <exception>
#include <iostream>
#include <set>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>
#include <yaml-cpp/yaml.h>
#include <rclcpp/rclcpp.hpp>

#include "zero_calibration_file.h"

namespace {

/**
 * @brief 启动独立标零子进程并等待退出。
 * @param _executable 标零程序路径。
 * @param _config_dir 驱动配置目录。
 * @param _steps_file 步骤 YAML 路径。
 * @param _motor_id 目标电机 ID。
 * @param _check 为 true 时只校验配置。
 * @return 正常退出码；信号终止时返回 128 加信号编号。
 * @throws std::runtime_error 无法创建子进程或等待失败。
 */
int RunCalibrationProcess(const std::string& _executable,
                          const std::string& _config_dir,
                          const std::string& _steps_file,
                          const std::string& _motor_id, bool _check) {
  const pid_t pid = fork();
  if (pid < 0)
    throw std::runtime_error("cannot start zero calibration process");
  if (pid == 0) {
    std::vector<std::string> args{_executable,    "--config-dir", _config_dir,
                                  "--steps-file", _steps_file,    "--motor-id",
                                  _motor_id};
    args.push_back(_check ? "--check" : "--yes");
    std::vector<char*> argv;
    for (auto& arg : args) argv.push_back(arg.data());
    argv.push_back(nullptr);
    execv(_executable.c_str(), argv.data());
    _exit(127);
  }
  int status = 0;
  while (waitpid(pid, &status, 0) < 0) {
    if (errno != EINTR)
      throw std::runtime_error("cannot wait for zero calibration process");
  }
  return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
}

/**
 * @brief 按步骤顺序为启用 auto_zero 的电机执行启动标零。
 * @param _config_dir 驱动配置目录。
 * @details 先校验全部选中步骤，再逐台启动标零子进程；主驱动须在此过程结束后打开 CAN。
 * @throws std::runtime_error 选中步骤缺失、重复、配置校验或标零失败。
 * @throws YAML::Exception 步骤文件读取或字段解析失败。
 */
void RunStartupCalibration(const std::string& _config_dir) {
  // 只处理配置中显式启用自动标零的电机。
  const auto& motors = tele_arm_driver::GetArmParams().GetMotorsInfo();
  std::set<std::string> selected;
  for (const auto& [id, motor] : motors)
    if (motor.auto_zero) selected.insert(id);
  if (selected.empty()) {
    std::cout << "Startup zero calibration: no motors selected\n";
    return;
  }

  const auto steps_file =
      tele_arm_driver::DefaultZeroCalibrationFile(_config_dir);
  const auto root = YAML::LoadFile(steps_file);
  const auto steps = root["zero_calibration"]["steps"];
  if (!steps || !steps.IsSequence())
    throw std::runtime_error("invalid zero_calibration.steps in " + steps_file);
  std::vector<std::string> ordered;
  std::set<std::string> seen;
  for (const auto& step : steps) {
    const auto id = step["motor_id"].as<std::string>();
    if (selected.count(id) && !seen.insert(id).second)
      throw std::runtime_error("duplicate zero calibration step: " + id);
    if (selected.count(id)) ordered.push_back(id);
  }
  if (seen != selected) {
    for (const auto& id : selected)
      if (!seen.count(id))
        throw std::runtime_error(
            "selected motor has no zero calibration step: " + id);
  }

  const auto executable =
      ament_index_cpp::get_package_prefix("tele_arm_driver") +
      "/lib/tele_arm_driver/zero_calibration_node";
  // Validate every selected step before any motor can be moved.
  for (const auto& id : ordered)
    if (RunCalibrationProcess(executable, _config_dir, steps_file, id, true) !=
        0)
      throw std::runtime_error("invalid zero calibration configuration for " +
                               id);
  for (const auto& id : ordered) {
    std::cout << "Startup zero calibration: " << id << std::endl;
    if (RunCalibrationProcess(executable, _config_dir, steps_file, id, false) !=
        0)
      throw std::runtime_error("zero calibration failed for " + id);
  }
}

}  // namespace

/**
 * @brief 加载配置、执行启动标零并运行 ROS 驱动。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 正常退出返回 0；启动或运行异常返回 1。
 */
int main(int argc, char** argv) {
  try {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("tele_arm_driver");
    const auto config_dir = node->declare_parameter<std::string>(
        "config_dir",
        ament_index_cpp::get_package_share_directory("tele_arm_driver") +
            "/config");
    const bool enable_auto_zero = node->declare_parameter<bool>("auto_zero", true);
    auto& params = tele_arm_driver::ParamsFactory::GetInstance();
    params.Init(config_dir);
    if (!params.LoadParams())
      throw std::runtime_error("invalid driver configuration");
    // 标零程序独占 CAN，必须在创建普通驱动任务前完成；传 auto_zero:=false 可单次跳过。
    if (enable_auto_zero) {
      RunStartupCalibration(config_dir);
    } else {
      std::cout << "Startup zero calibration: skipped by parameter auto_zero=false\n";
    }
    auto manager = std::make_shared<tele_arm_driver::DriverManager>();
    manager->SetNode(node);
    manager->Initialize();
    manager->StartAllTasks();
    // A weak capture remains safe if shutdown happens after stack unwinding.
    rclcpp::on_shutdown(
        [weak = std::weak_ptr<tele_arm_driver::DriverManager>(manager)] {
          if (auto m = weak.lock()) m->StopAllTasks();
        });
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                      2);
    executor.add_node(node);
    executor.spin();
    manager->StopAllTasks();
    executor.remove_node(node);
    manager.reset();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "Driver startup/runtime failure: " << e.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
