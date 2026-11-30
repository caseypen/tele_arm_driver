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
  tasks_.clear();
}

void DriverManager::Initialize() {
  InitializeHeartbeat();

  // 任务持有总线的非拥有指针，因此先创建总线，再创建驱动任务。
  if (!InitializeCanBuses())
    throw std::runtime_error("CAN bus initialization failed");

  const auto& bus_configs = GetCanParams().GetCanBusParam();
  std::unordered_map<std::string, damiao_canbus::CANBus*> bus_ptrs;
  bus_ptrs.reserve(bus_configs.size());
  for (const auto& [name, config] : bus_configs) {
    bus_ptrs.emplace(name, manager_can_buses_.at(name).get());
  }
  auto task = std::make_shared<ArmDriverTask>(&task_manager_, "arm_task",
                                             bus_ptrs);
  task->SetNode(node_);
  tasks_.push_back(task);
}

void DriverManager::StartAllTasks() { task_manager_.StartAll(); }

void DriverManager::StopAllTasks() { task_manager_.StopAll(); }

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

void DriverManager::InitializeHeartbeat() {
  heartbeat_pub_ =
      node_->create_publisher<std_msgs::msg::Header>("/driver_heart", 10);
  heartbeat_timer_ =
      node_->create_wall_timer(std::chrono::seconds(1), [this]() {
        std_msgs::msg::Header msg;
        msg.stamp = node_->now();
        msg.frame_id = "driver_alive";
        heartbeat_pub_->publish(msg);
      });
}

}  // namespace tele_arm_driver
