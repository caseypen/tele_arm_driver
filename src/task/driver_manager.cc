#include "task/driver_manager.h"

#include <stdexcept>

#include "params/params_factory.h"
#include "utils/logger.h"
#include "utils/version.h"

namespace tele_arm_driver {

DriverManager::DriverManager() {
  std::string project_version = std::string(PROJECT_VERSION);
  LOG_INFO("[DriverManager] Driver Manager Version < {} >", project_version);
}

DriverManager::~DriverManager() {
  StopAllTasks();
  arm_task_.reset();
}

void DriverManager::Initialize() {
  // 任务持有总线的非拥有指针，因此先创建总线，再创建驱动任务。
  if (!InitializeCanBuses())
    throw std::runtime_error("CAN bus initialization failed");

  const auto& bus_configs = GetCanParams().GetCanBusParam();
  std::unordered_map<std::string, damiao_canbus::CANBus*> bus_ptrs;
  bus_ptrs.reserve(bus_configs.size());
  for (const auto& [name, config] : bus_configs) {
    bus_ptrs.emplace(name, manager_can_buses_.at(name).get());
  }
  arm_task_ = std::make_shared<ArmDriverTask>("arm_task", bus_ptrs);
  arm_task_->SetNode(node_);
}

void DriverManager::StartAllTasks() {
  if (arm_task_) arm_task_->Start();
}

void DriverManager::StopAllTasks() {
  if (arm_task_) arm_task_->Stop();
}

bool DriverManager::InitializeCanBuses() {
  LOG_INFO("Initializing CAN buses...");
  const auto& can_param = GetCanParams();
  const bool auto_disable_on_timeout = can_param.GetAutoDisableOnTimeout();
  if (can_param.GetCanBusParam().empty()) {
    LOG_ERROR("Can buses empty!");
    return false;
  }
  for (const auto& [bus_name, bus_config] : can_param.GetCanBusParam()) {
    try {
      auto bus = std::make_unique<damiao_canbus::CANBus>(bus_config.interface,
                                                         bus_config.enable_fd);
      if (!bus->IsInitialized()) {
        return false;
      }
      bus->EnableAutoTimeoutProtection(
          auto_disable_on_timeout,
          bus_config.timeout_ms > 0 ? bus_config.timeout_ms : 1000);
      manager_can_buses_[bus_name] = std::move(bus);
      LOG_INFO("CAN bus '{}' initialized on {}", bus_name,
               bus_config.interface);
    } catch (const damiao_canbus::CANSocketException& e) {
      LOG_ERROR("Failed to initialize CAN bus '{}': {}", bus_name, e.what());
      return false;
    } catch (const std::exception& e) {
      LOG_ERROR("Unknown error initializing CAN bus '{}': {}", bus_name,
                e.what());
      return false;
    }
  }

  LOG_INFO("All CAN buses initialized successfully");
  return true;
}

}  // namespace tele_arm_driver
