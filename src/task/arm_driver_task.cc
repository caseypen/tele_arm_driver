#include "task/arm_driver_task.h"

#include <algorithm>
#include <functional>
#include <stdexcept>

#include "params/params_factory.h"
#include "utils/logger.h"
#include "utils/utils_timer.h"

namespace tele_arm_driver {
namespace {
constexpr std::uint8_t kPubHeadArm = 1u << 0;
constexpr std::uint8_t kPubTailArm = 1u << 1;
constexpr std::uint8_t kPubHeadGripper = 1u << 2;
constexpr std::uint8_t kPubTailGripper = 1u << 3;
constexpr std::uint8_t kPubControlInterfaces = 1u << 4;
constexpr std::uint8_t kPubAll =
    kPubHeadArm | kPubTailArm | kPubHeadGripper | kPubTailGripper |
    kPubControlInterfaces;
}  // namespace

ArmDriverTask::ArmDriverTask(
    PeriodicTaskManager* _task_manager, std::string _name,
    std::unordered_map<std::string, damiao_canbus::CANBus*> _can_buses)
    : PeriodicTask(_task_manager, 0.005, _name),
      can_buses_(_can_buses),
      initialized_flag_(false),
      start_thread_flag_(false) {}

void ArmDriverTask::Init() {
  LOG_INFO("[ArmDriverTask] Init ArmDriverTask");
  ArmParam& arm_param = GetArmParams();
  basic_config_ = arm_param.GetArmBasicParam();
  motors_info_ = arm_param.GetMotorsInfo();
  if (!InitializeMotors())
    throw std::runtime_error("motor initialization failed");
  const auto& motion_config = GetMotionParams();
  // 共享超时同时约束原生 MIT 与位置保持，与各臂是否启用适配无关。
  hold_feedback_timeout_ =
      std::chrono::duration<double>(motion_config.feedback_timeout_s);
  for (const auto& arm : motion_config.arms) {
    auto interface = std::make_unique<ControlInterface>(*this, arm);
    interface->Initialize();
    control_interfaces_.push_back(std::move(interface));
  }
  RegisterPubSub();
  for (auto& [id, info] : motors_info_) {
    info.device->SetStateCallback(
        [this, id](std::uint8_t, const damiao_canbus::JointState& _state) {
          const auto value = ConvertToMotorState(id, _state);
          const auto now = MotorCommandCache::Clock::now();
          const auto* info = GetMotorInfo(id);
          bool wake_publish = false;
          {
            std::lock_guard<std::mutex> lock(latest_commands_mutex_);
            latest_commands_.Observe(value, now, info->min_pos, info->max_pos,
                                     info->torque_threshold);
            if (id == "head_arm_j1") {
              arm_rx_mask_[0] |= (1u << 0);
            } else if (id == "head_arm_j2") {
              arm_rx_mask_[0] |= (1u << 1);
            } else if (id == "head_arm_j3") {
              arm_rx_mask_[0] |= (1u << 2);
            } else if (id == "head_arm_j4") {
              arm_rx_mask_[0] |= (1u << 3);
            } else if (id == "tail_arm_j1") {
              arm_rx_mask_[1] |= (1u << 0);
            } else if (id == "tail_arm_j2") {
              arm_rx_mask_[1] |= (1u << 1);
            } else if (id == "tail_arm_j3") {
              arm_rx_mask_[1] |= (1u << 2);
            } else if (id == "tail_arm_j4") {
              arm_rx_mask_[1] |= (1u << 3);
            } else if (id == "head_arm_gripper") {
              pending_publish_mask_ |= kPubHeadGripper | kPubControlInterfaces;
              wake_publish = true;
            } else if (id == "tail_arm_gripper") {
              pending_publish_mask_ |= kPubTailGripper | kPubControlInterfaces;
              wake_publish = true;
            }
            if (arm_rx_mask_[0] == 0x0Fu) {
              arm_rx_mask_[0] = 0;
              pending_publish_mask_ |= kPubHeadArm | kPubControlInterfaces;
              wake_publish = true;
            }
            if (arm_rx_mask_[1] == 0x0Fu) {
              arm_rx_mask_[1] = 0;
              pending_publish_mask_ |= kPubTailArm | kPubControlInterfaces;
              wake_publish = true;
            }
          }
          // 每个电机最多属于一个臂的五路反馈集合。
          if (auto* interface = FindInterfaceForMotor(id))
            interface->RecordFeedback(id, value, now);
          if (wake_publish) state_publish_cv_.notify_one();
        });
  }
  initialized_flag_ = true;
}

void ArmDriverTask::Run() {
  if (!initialized_flag_) {
    LOG_ERROR("Cannot run: node not initialized");
    return;
  }

  if (!start_thread_flag_) {
    start_thread_flag_ = true;
    state_publish_thread_ =
        std::thread(&ArmDriverTask::StatePublishThread, this);
    LOG_INFO("State publish thread started: {} Hz",
             basic_config_.state_publish_rate);

    for (auto& [name, bus] : can_buses_) {
      bus->StartReceiveThread();
      LOG_INFO("CAN bus '{}' receive thread started", name);
    }

    StabilizeInitialModesAfterRxStart();

    if (!EnableAllMotors(true)) {
      LOG_WARN("Failed to enable one or more motors during startup");
    }

    for (const auto& [bus_name, bus_cfg] : basic_config_.can_buses) {
      bus_send_threads_[bus_name] =
          std::thread(&ArmDriverTask::BusSendThread, this, bus_name);
      LOG_INFO("Bus send thread '{}' started: {} Hz, inter_frame={}us",
               bus_name, bus_cfg.frequency, bus_cfg.inter_frame_delay_us);
    }
  }
}

void ArmDriverTask::Cleanup() {
  start_thread_flag_ = false;
  {
    std::lock_guard<std::mutex> lock(latest_commands_mutex_);
    latest_commands_.clear();
    arm_rx_mask_ = {0, 0};
    pending_publish_mask_ = 0;
  }
  state_publish_cv_.notify_all();

  for (auto& [name, thread] : bus_send_threads_) {
    if (thread.joinable()) {
      thread.join();
    }
    LOG_INFO("Bus send thread '{}' stopped", name);
  }
  bus_send_threads_.clear();

  state_publish_cv_.notify_all();
  if (state_publish_thread_.joinable()) {
    state_publish_thread_.join();
    LOG_INFO("State publish thread stopped");
  }

  const bool motors_disabled = EnableAllMotors(false);
  if (!motors_disabled) {
    LOG_ERROR("Failed to disable all arm motors during shutdown");
  }

  constexpr int kMaxGripperDisableAttempts = 3;
  for (const char* gripper_id : {"head_arm_gripper", "tail_arm_gripper"}) {
    if (!GetMotorInfo(gripper_id)) continue;
    bool disabled = false;
    for (int attempt = 1; attempt <= kMaxGripperDisableAttempts; ++attempt) {
      disabled = EnableMotor(gripper_id, false);
      if (disabled) {
        break;
      }
      LOG_WARN("Retrying gripper {} disable ({}/{})", gripper_id, attempt,
               kMaxGripperDisableAttempts);
    }
    if (!disabled) {
      LOG_ERROR("Gripper {} could not be confirmed disabled during shutdown",
                gripper_id);
    }
  }

  for (auto& [name, bus] : can_buses_) {
    bus->StopReceiveThread();
    LOG_INFO("CAN bus '{}' stopped", name);
  }

  LOG_INFO("TelearmDriverNode shutdown complete");
}

bool ArmDriverTask::InitializeMotors() {
  for (auto& bus : can_buses_) {
    std::string bus_name = bus.first;
    for (auto& motor : motors_info_) {
      if (bus_name == motor.second.bus_name) {
        motor.second.device = CreateMotor(motor.second, *bus.second);
        if (!motor.second.device) {
          LOG_ERROR("Failed to create motor: {}", motor.second.motor_id);
          return false;
        }

        if (!bus.second->RegisterDevice(motor.second.device)) {
          LOG_ERROR("Failed to register motor to CAN bus: {}",
                    motor.second.motor_id);
          return false;
        }

        if (!SetMotorInitialMode(motor.second)) {
          LOG_WARN("Failed to set initial mode for motor: {}",
                   motor.second.motor_id);
        }
      }
    }
  }
  // 清理 disabled bus 上的电机（device 为空），避免后续回调空指针崩溃
  for (auto it = motors_info_.begin(); it != motors_info_.end();) {
    if (!it->second.device) {
      LOG_INFO("Motor {} on disabled bus '{}' removed", it->first,
               it->second.bus_name);
      it = motors_info_.erase(it);
    } else {
      ++it;
    }
  }
  LOG_INFO("All motors initialized successfully: {} motors total",
           motors_info_.size());
  return true;
}

void ArmDriverTask::RegisterPubSub() {
  LOG_INFO("Initializing ROS interface...");
  const auto command_qos = rclcpp::QoS(rclcpp::KeepLast(1));

  head_gripper_state_pub_ =
      node_->create_publisher<tele_arm_msgs::msg::ActuatorState>(
          basic_config_.head_gripper_state_topic, 10);
  tail_gripper_state_pub_ =
      node_->create_publisher<tele_arm_msgs::msg::ActuatorState>(
          basic_config_.tail_gripper_state_topic, 10);
  head_arm_state_pub_ =
      node_->create_publisher<tele_arm_msgs::msg::ArmMotorsState>(
          basic_config_.head_arm_state_topic, 10);
  tail_arm_state_pub_ =
      node_->create_publisher<tele_arm_msgs::msg::ArmMotorsState>(
          basic_config_.tail_arm_state_topic, 10);

  motor_cmd_sub_ = node_->create_subscription<tele_arm_msgs::msg::MotorCommand>(
      basic_config_.motor_command_topic, command_qos,
      std::bind(&ArmDriverTask::MotorCommandCallback, this,
                std::placeholders::_1));
  head_gripper_cmd_sub_ =
      node_->create_subscription<tele_arm_msgs::msg::MotorCommand>(
          basic_config_.head_gripper_cmd_topic, command_qos,
          std::bind(&ArmDriverTask::HeadGripperControlCallback, this,
                    std::placeholders::_1));
  tail_gripper_cmd_sub_ =
      node_->create_subscription<tele_arm_msgs::msg::MotorCommand>(
          basic_config_.tail_gripper_cmd_topic, command_qos,
          std::bind(&ArmDriverTask::TailGripperControlCallback, this,
                    std::placeholders::_1));
  head_arm_cmd_sub_ =
      node_->create_subscription<tele_arm_msgs::msg::MotorControlArray>(
          basic_config_.head_arm_cmd_topic, command_qos,
          std::bind(&ArmDriverTask::HeadArmControlCallback, this,
                    std::placeholders::_1));
  tail_arm_cmd_sub_ =
      node_->create_subscription<tele_arm_msgs::msg::MotorControlArray>(
          basic_config_.tail_arm_cmd_topic, command_qos,
          std::bind(&ArmDriverTask::TailArmControlCallback, this,
                    std::placeholders::_1));

  enable_motor_srv_ = node_->create_service<tele_arm_msgs::srv::EnableMotor>(
      basic_config_.enable_motor_service,
      std::bind(&ArmDriverTask::EnableMotorCallback, this,
                std::placeholders::_1, std::placeholders::_2));
  set_motor_mode_srv_ = node_->create_service<tele_arm_msgs::srv::SetMotorMode>(
      basic_config_.set_motor_mode_service,
      std::bind(&ArmDriverTask::SetMotorModeCallback, this,
                std::placeholders::_1, std::placeholders::_2));
  set_motor_zero_srv_ = node_->create_service<tele_arm_msgs::srv::SetMotorZero>(
      basic_config_.set_motor_zero_service,
      std::bind(&ArmDriverTask::SetMotorZeroCallback, this,
                std::placeholders::_1, std::placeholders::_2));

  for (std::size_t arm = 0; arm < hold_services_.size(); ++arm) {
    const std::string group = arm == 0 ? "head_arm" : "tail_arm";
    if (!GetMotorInfo(group + "_j1")) continue;
    const auto& topic = arm == 0 ? basic_config_.head_arm_cmd_topic
                                 : basic_config_.tail_arm_cmd_topic;
    using Query = tele_arm_msgs::srv::GetMitReference;
    reference_services_[arm] = node_->create_service<Query>(
        topic + "/mit_reference",
        [this, group](Query::Request::SharedPtr request, Query::Response::SharedPtr reply) {
          reply->age_s = -1.0;
          auto* info = GetMotorInfo(request->motor_id);
          if (request->motor_id.rfind(group + "_j", 0) != 0 || !info) return;
          std::lock_guard<std::recursive_mutex> io(command_io_mutex_);
          std::lock_guard<std::mutex> lock(latest_commands_mutex_);
          *reply = latest_commands_.GetMitReference(request->motor_id,
                       MotorCommandCache::Clock::now(), hold_feedback_timeout_);
          if (reply->age_s < 0.) return;
          // CreateMotor only installs Damiao joints. Report SDK bounds before wire quantization.
          const auto& limits =
              static_cast<damiao_canbus::DamiaoJoint&>(*info->device).GetParams();
          auto& c = reply->command;
          c.position = std::clamp<double>(c.position, -limits.p_max, limits.p_max);
          c.velocity = std::clamp<double>(c.velocity, -limits.v_max, limits.v_max);
          c.kp = std::clamp<double>(c.kp, 0., limits.kp_max);
          c.kd = std::clamp<double>(c.kd, 0., limits.kd_max);
          c.torque = std::clamp<double>(c.torque, -limits.t_max, limits.t_max);
        });
    hold_services_[arm] = node_->create_service<std_srvs::srv::Trigger>(
        topic.substr(0, topic.rfind('/')) + "/hold",
        [this, group](std_srvs::srv::Trigger::Request::SharedPtr,
                      std_srvs::srv::Trigger::Response::SharedPtr _response) {
          _response->success = HoldArm(group, _response->message);
        });
  }

  heartbeat_timer_ = node_->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&ArmDriverTask::HeartbeatCallback, this));

  LOG_INFO("ROS interface initialized successfully");
}

void ArmDriverTask::StatePublishThread() {
  // 事件驱动发布：每臂四路关节 CAN 回帧集齐即刻发布，彻底消除独立 500 Hz 定时器与总线收帧的拍频丢帧；
  // 任一通道超过 10 ms 未集齐时由兜底心跳触发发布，确保断联/超时状态按时上报。
  constexpr auto kFallbackPeriod = std::chrono::milliseconds(10);
  const auto init_tp = std::chrono::steady_clock::now();
  std::array<std::chrono::steady_clock::time_point, 5> last_pub{
      init_tp, init_tp, init_tp, init_tp, init_tp};

  while (start_thread_flag_ && running_flag_ && rclcpp::ok()) {
    std::uint8_t mask = 0;
    {
      std::unique_lock<std::mutex> lock(latest_commands_mutex_);
      state_publish_cv_.wait_for(lock, kFallbackPeriod, [this] {
        return !start_thread_flag_ || !running_flag_ ||
               pending_publish_mask_ != 0;
      });
      if (!start_thread_flag_ || !running_flag_ || !rclcpp::ok()) break;
      mask = pending_publish_mask_;
      pending_publish_mask_ = 0;
    }
    const auto now = std::chrono::steady_clock::now();
    for (std::size_t bit = 0; bit < 5; ++bit) {
      if ((mask & (1u << bit)) != 0) {
        last_pub[bit] = now;
      } else if (now - last_pub[bit] >= kFallbackPeriod) {
        mask |= static_cast<std::uint8_t>(1u << bit);
        last_pub[bit] = now;
      }
    }
    if (mask != 0) PublishMotorStatesMask(mask);
  }
}

void ArmDriverTask::PublishMotorStates() { PublishMotorStatesMask(kPubAll); }

void ArmDriverTask::PublishMotorStatesMask(std::uint8_t _mask) {
  // 单电机时间戳只在 CAN 回调中生成；未收到采样时保留空消息。
  auto get_motor_state =
      [this](
          const std::string& _motor_id) -> tele_arm_msgs::msg::ActuatorState {
    std::optional<tele_arm_msgs::msg::ActuatorState> sample;
    {
      std::lock_guard<std::mutex> lock(latest_commands_mutex_);
      sample = latest_commands_.ReadFeedback(_motor_id);
    }
    if (!sample) return tele_arm_msgs::msg::ActuatorState{};
    auto state = std::move(*sample);
    const auto* info = GetMotorInfo(_motor_id);
    if (info && info->device &&
        static_cast<damiao_canbus::CANDevice*>(info->device.get())
                ->GetState() == damiao_canbus::DeviceState::DISCONNECTED) {
      state.is_connected = false;
      state.error_msg = "Motor disconnected (timeout)";
    }
    return state;
  };

  if ((_mask & kPubHeadGripper) != 0) {
    head_gripper_state_pub_->publish(get_motor_state("head_arm_gripper"));
  }
  if ((_mask & kPubTailGripper) != 0) {
    tail_gripper_state_pub_->publish(get_motor_state("tail_arm_gripper"));
  }
  if ((_mask & kPubHeadArm) != 0) {
    tele_arm_msgs::msg::ArmMotorsState head_arm_state_msg;
    head_arm_state_msg.header.stamp = node_->now();
    head_arm_state_msg.header.frame_id = "telearm";
    head_arm_state_msg.arm_j1 = get_motor_state("head_arm_j1");
    head_arm_state_msg.arm_j2 = get_motor_state("head_arm_j2");
    head_arm_state_msg.arm_j3 = get_motor_state("head_arm_j3");
    head_arm_state_msg.arm_j4 = get_motor_state("head_arm_j4");
    head_arm_state_pub_->publish(head_arm_state_msg);
  }
  if ((_mask & kPubTailArm) != 0) {
    tele_arm_msgs::msg::ArmMotorsState tail_arm_state_msg;
    tail_arm_state_msg.header.stamp = node_->now();
    tail_arm_state_msg.header.frame_id = "telearm";
    tail_arm_state_msg.arm_j1 = get_motor_state("tail_arm_j1");
    tail_arm_state_msg.arm_j2 = get_motor_state("tail_arm_j2");
    tail_arm_state_msg.arm_j3 = get_motor_state("tail_arm_j3");
    tail_arm_state_msg.arm_j4 = get_motor_state("tail_arm_j4");
    tail_arm_state_pub_->publish(tail_arm_state_msg);
  }
  if ((_mask & kPubControlInterfaces) != 0) {
    for (auto& interface : control_interfaces_) interface->PublishFeedback();
  }
}

void ArmDriverTask::BusSendThread(const std::string& _bus_name) {
  const auto& cfg = basic_config_.can_buses.at(_bus_name);
  // 每条总线独立按配置频率调度其电机命令。
  const auto period = std::chrono::microseconds(1000000 / cfg.frequency);
  const int inter_us = cfg.inter_frame_delay_us;

  std::vector<std::string> motor_ids;
  for (const auto& [mid, info] : motors_info_) {
    if (info.bus_name == _bus_name) {
      motor_ids.push_back(mid);
    }
  }
  std::sort(motor_ids.begin(), motor_ids.end());
  const int n = static_cast<int>(motor_ids.size());

  if (n == 0) {
    LOG_WARN("Bus send thread '{}': no motors, exiting", _bus_name);
    return;
  }

  LOG_INFO("Bus send thread '{}': {} Hz, {} motors, inter_frame={}us",
           _bus_name, cfg.frequency, n, inter_us);

  auto next_time = std::chrono::steady_clock::now();

  while (running_flag_) {
    next_time += period;

    for (int i = 0; i < n; ++i) {
      if (inter_us > 0 && i > 0) {
        const auto delay_end = std::chrono::steady_clock::now() +
                               std::chrono::microseconds(inter_us);
        WaitUntilWithSpin(delay_end, std::chrono::microseconds(80));
      }
      std::lock_guard<std::recursive_mutex> io(command_io_mutex_);
      std::optional<tele_arm_msgs::msg::MotorCommand> command;
      {
        std::lock_guard<std::mutex> lock(latest_commands_mutex_);
        command = latest_commands_.Read(
            motor_ids[i], MotorCommandCache::Clock::now(),
            std::chrono::milliseconds(basic_config_.max_command_age_ms),
            hold_feedback_timeout_);
      }
      if (!command) {
        // 无命令时只为运控接入的电机补一次查询，保持五路反馈推进。
        if (FindInterfaceForMotor(motor_ids[i])) {
          auto* info = GetMotorInfo(motor_ids[i]);
          auto motor =
              std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(info->device);
          if (motor) motor->ReadState(*can_buses_.at(_bus_name));
        }
        continue;
      }
      if (ExecuteMotorCommand(*command) && command->control_mode == WM_IDLE) {
        std::lock_guard<std::mutex> lock(latest_commands_mutex_);
        latest_commands_.erase(motor_ids[i]);
      }
    }

    const auto now = std::chrono::steady_clock::now();
    if (next_time <= now) {
      next_time = now + period;
    }
    constexpr auto kSpinWindow = std::chrono::microseconds(100);
    WaitUntilWithSpin(next_time, kSpinWindow);
  }

  LOG_INFO("Bus send thread '{}' exiting", _bus_name);
}

std::shared_ptr<damiao_canbus::JointDevice> ArmDriverTask::CreateMotor(
    const MotorInfo& _info, damiao_canbus::CANBus& _bus) {
  std::shared_ptr<damiao_canbus::JointDevice> device;

  if (_info.motor_type.find("damiao") == 0) {
    damiao_canbus::DamiaoMotorType motor_type;

    if (_info.motor_type == "damiao_4310") {
      motor_type = damiao_canbus::DamiaoMotorType::DM_J4310;
    } else if (_info.motor_type == "damiao_4340") {
      motor_type = damiao_canbus::DamiaoMotorType::DM_J4340;
    } else if (_info.motor_type == "damiao_4340p") {
      motor_type = damiao_canbus::DamiaoMotorType::DM_J4340P;
    } else if (_info.motor_type == "damiao_3507") {
      motor_type = damiao_canbus::DamiaoMotorType::DM_J3507;
    } else if (_info.motor_type == "damiao_6006") {
      motor_type = damiao_canbus::DamiaoMotorType::DM_J6006;
    } else if (_info.motor_type == "damiao_8006") {
      motor_type = damiao_canbus::DamiaoMotorType::DM_J8006;
    } else if (_info.motor_type == "damiao_8009") {
      motor_type = damiao_canbus::DamiaoMotorType::DM_J8009;
    } else if (_info.motor_type == "damiao_8009p") {
      motor_type = damiao_canbus::DamiaoMotorType::DM_J8009P;
    } else {
      LOG_ERROR("Unknown Damiao motor type: {}", _info.motor_type);
      return nullptr;
    }

    auto motor = std::make_shared<damiao_canbus::DamiaoJoint>(
        _info.can_id, _info.master_id, motor_type, _bus);
    // 协议范围用于 CAN 编解码，具体运动限制由上层配置决定。
    if (_info.protocol_limits) motor->SetParams(*_info.protocol_limits);
    device = motor;

  } else {
    LOG_ERROR("Unknown motor type: {}", _info.motor_type);
    return nullptr;
  }

  return device;
}

MotorInfo* ArmDriverTask::GetMotorInfo(const std::string& _motor_id) {
  auto it = motors_info_.find(_motor_id);
  if (it != motors_info_.end()) {
    return &it->second;
  }
  return nullptr;
}

ControlInterface* ArmDriverTask::FindInterfaceForMotor(
    const std::string& _motor_id) {
  for (auto& interface : control_interfaces_)
    if (interface->ContainsMotor(_motor_id)) return interface.get();
  return nullptr;
}

tele_arm_msgs::msg::ActuatorState ArmDriverTask::ConvertToMotorState(
    const std::string& _motor_id, const damiao_canbus::JointState& _state) {
  tele_arm_msgs::msg::ActuatorState msg;
  msg.motor_id = _motor_id;

  MotorInfo* info = GetMotorInfo(_motor_id);
  double dir = 1.0;

  if (info) {
    msg.can_id = info->can_id;
    dir = static_cast<double>(info->direction);

    if (info->device) {
      msg.is_connected =
          (static_cast<damiao_canbus::CANDevice*>(info->device.get())
               ->GetState() != damiao_canbus::DeviceState::DISCONNECTED);
    } else {
      msg.is_connected = false;
    }
  } else {
    msg.is_connected = false;
  }

  // 位置、速度和力矩使用同一逻辑方向，电流和温度保留原值。
  msg.position = _state.position * dir;
  msg.velocity = _state.velocity * dir;
  msg.torque = _state.torque * dir;
  msg.current = _state.current;
  msg.temp_mos = _state.temp_mos;
  msg.temp_motor = _state.temp_motor;

  msg.is_enabled = _state.is_enabled;

  msg.error_code = _state.error_code;

  msg.work_mode = WorkMode::WM_UNKNOW;
  if (info && info->device) {
    if (info->motor_type.find("damiao") == 0) {
      auto damiao =
          std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(info->device);
      if (damiao) {
        auto damiao_mode = damiao->GetWorkMode();
        switch (damiao_mode) {
          case damiao_canbus::DamiaoWorkMode::MIT:
            msg.work_mode = WorkMode::WM_MIT;
            break;
          case damiao_canbus::DamiaoWorkMode::POSITION_VELOCITY:
            msg.work_mode = WorkMode::WM_POSITION_VELOCITY;
            break;
          case damiao_canbus::DamiaoWorkMode::VELOCITY:
            msg.work_mode = WorkMode::WM_VELOCITY;
            break;
          case damiao_canbus::DamiaoWorkMode::TORQUE_POSITION:
            msg.work_mode = WorkMode::WM_TORQUE_POSITION;
            break;
          default:
            msg.work_mode = WorkMode::WM_UNKNOW;
            break;
        }
      }
    }
  }

  if (!msg.is_connected) {
    msg.error_msg = "Motor disconnected (timeout)";
  } else if (_state.error_code != 0) {
    msg.error_msg = "Error code: " + std::to_string(_state.error_code);
  } else {
    msg.error_msg = "";
  }

  msg.header.stamp = node_->now();

  return msg;
}

bool ArmDriverTask::EnableMotor(const std::string& _motor_id, bool _enable,
                                std::string* _failure_reason) {
  std::lock_guard<std::recursive_mutex> io(command_io_mutex_);
  if (_failure_reason) _failure_reason->clear();
  const auto fail = [_failure_reason](const std::string& _reason) {
    if (_failure_reason) *_failure_reason = _reason;
    return false;
  };
  // 使能状态改变前清除旧命令，避免总线线程再次发送旧目标。
  {
    std::lock_guard<std::mutex> lock(latest_commands_mutex_);
    latest_commands_.erase(_motor_id);
  }
  MotorInfo* info = GetMotorInfo(_motor_id);
  if (!info) {
    LOG_ERROR("Motor not found: {}", _motor_id);
    return fail("Motor not found");
  }

  auto bus_it = can_buses_.find(info->bus_name);
  if (bus_it == can_buses_.end()) {
    return fail("CAN bus not found: " + info->bus_name);
  }

  bool cmd_sent = false;
  bool zero_sent = true;
  if (_enable) {
    cmd_sent = info->device->Enable(*bus_it->second);
  } else {
    zero_sent = info->device->ControlVelocity(*bus_it->second, 0.0);
    cmd_sent = info->device->Disable(*bus_it->second);
  }

  if (!cmd_sent) {
    LOG_ERROR("Failed to send {} command: {}", _enable ? "enable" : "disable",
              _motor_id);
    return fail("Failed to send CAN command");
  }

  if (info->motor_type.find("damiao") == 0) {
    LOG_INFO("Damiao motor {} {} command sent, waiting for feedback...",
             _motor_id, _enable ? "enable" : "disable");

    const int max_wait_ms = 500;
    const int check_interval_ms = 10;
    const int query_interval_ms = 50;
    int waited_ms = 0;
    auto damiao =
        std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(info->device);

    while (waited_ms < max_wait_ms) {
      if (damiao && waited_ms % query_interval_ms == 0) {
        if (!damiao->ReadState(*bus_it->second)) {
          LOG_WARN("Failed to query motor {} during {} confirmation", _motor_id,
                   _enable ? "enable" : "disable");
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(check_interval_ms));
      waited_ms += check_interval_ms;

      if (info->device->IsEnabled() == _enable) {
        LOG_INFO("Damiao motor {} {} successfully, waited={}ms", _motor_id,
                 _enable ? "enabled" : "disabled", waited_ms);
        return zero_sent
                   ? true
                   : fail("Motor disabled, but failed to send zero velocity");
      }
    }

    LOG_WARN("Damiao motor {} {} timeout: command sent but state not confirmed",
             _motor_id, _enable ? "enable" : "disable");
    return fail(
        fmt::format("CAN command sent; feedback timeout after {} ms "
                    "(enabled={}, error_code={}, last_rx_age_ms={})",
                    max_wait_ms, info->device->IsEnabled(),
                    info->device->GetState().error_code,
                    info->device->GetMillisecondsSinceLastCommunication()));

  } else {
    LOG_INFO("Motor {} {} command sent", _motor_id,
             _enable ? "enable" : "disable");
    return zero_sent ? cmd_sent
                     : fail("Disable sent, but failed to send zero velocity");
  }
}

bool ArmDriverTask::EnableAllMotors(bool _enable) {
  LOG_INFO("{} all motors...", _enable ? "Enabling" : "Disabling");

  int success_count = 0;
  int total_count = 0;

  for (auto& [motor_id, info] : motors_info_) {
    total_count++;
    if (EnableMotor(motor_id, _enable)) {
      success_count++;
    }
  }

  LOG_INFO("{} motors: {}/{} succeeded", _enable ? "Enabled" : "Disabled",
           success_count, total_count);

  return (success_count == total_count);
}

bool ArmDriverTask::ParseDamiaoInitialMode(
    const std::string& _initial_mode,
    damiao_canbus::DamiaoWorkMode& _mode) const {
  if (_initial_mode == "mit") {
    _mode = damiao_canbus::DamiaoWorkMode::MIT;
    return true;
  }
  if (_initial_mode == "position_velocity") {
    _mode = damiao_canbus::DamiaoWorkMode::POSITION_VELOCITY;
    return true;
  }
  if (_initial_mode == "velocity") {
    _mode = damiao_canbus::DamiaoWorkMode::VELOCITY;
    return true;
  }
  if (_initial_mode == "torque_position") {
    _mode = damiao_canbus::DamiaoWorkMode::TORQUE_POSITION;
    return true;
  }
  return false;
}

void ArmDriverTask::StabilizeInitialModesAfterRxStart() {
  // 接收线程就绪后重新设置并查询模式，避免启动时漏读切换反馈。
  constexpr auto kRxWarmup = std::chrono::milliseconds(30);
  std::this_thread::sleep_for(kRxWarmup);

  int reapplied_total = 0;
  int reapplied_success = 0;
  for (auto& [motor_id, info] : motors_info_) {
    if (info.initial_mode.empty() || info.initial_mode == "auto") {
      continue;
    }
    reapplied_total++;
    if (SetMotorInitialMode(info)) {
      reapplied_success++;
    } else {
      LOG_WARN("Reapply initial mode failed for motor {}", motor_id);
    }
  }
  LOG_INFO("Initial mode reapply after RX start: {}/{} succeeded",
           reapplied_success, reapplied_total);

  constexpr auto kFeedbackWait = std::chrono::milliseconds(20);
  std::this_thread::sleep_for(kFeedbackWait);

  for (auto& [motor_id, info] : motors_info_) {
    if (info.motor_type.find("damiao") != 0 || info.initial_mode.empty() ||
        info.initial_mode == "auto") {
      continue;
    }

    auto bus_it = can_buses_.find(info.bus_name);
    if (bus_it == can_buses_.end()) {
      continue;
    }

    auto damiao =
        std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(info.device);
    if (!damiao) {
      continue;
    }
    damiao->QueryWorkMode(*bus_it->second);
  }

  std::this_thread::sleep_for(kFeedbackWait);

  int mismatch_count = 0;
  for (auto& [motor_id, info] : motors_info_) {
    if (info.motor_type.find("damiao") != 0 || info.initial_mode.empty() ||
        info.initial_mode == "auto") {
      continue;
    }

    damiao_canbus::DamiaoWorkMode expected_mode;
    if (!ParseDamiaoInitialMode(info.initial_mode, expected_mode)) {
      continue;
    }

    auto bus_it = can_buses_.find(info.bus_name);
    if (bus_it == can_buses_.end()) {
      continue;
    }

    auto damiao =
        std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(info.device);
    if (!damiao) {
      continue;
    }

    if (damiao->GetWorkMode() == expected_mode) {
      continue;
    }

    mismatch_count++;
    LOG_WARN(
        "Damiao motor {} mode mismatch after warmup, expected '{}' "
        "current={}, "
        "retrying switch",
        motor_id, info.initial_mode, static_cast<int>(damiao->GetWorkMode()));
    const bool sent = damiao->SwitchWorkMode(*bus_it->second, expected_mode);
    if (sent) {
      damiao->SetWorkMode_Internal(expected_mode);
    }
  }

  if (mismatch_count > 0) {
    LOG_INFO("Damiao mode mismatch retry finished, mismatch count={}",
             mismatch_count);
  } else {
    LOG_INFO("Damiao mode verification passed after RX start");
  }
}

bool ArmDriverTask::SetMotorInitialMode(const MotorInfo& _info) {
  if (_info.motor_type.find("damiao") == 0) {
    auto damiao =
        std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(_info.device);
    if (!damiao) {
      LOG_ERROR("Failed to cast to DamiaoJoint: {}", _info.motor_id);
      return false;
    }

    if (!_info.initial_mode.empty() && _info.initial_mode != "auto") {
      auto bus_it = can_buses_.find(_info.bus_name);
      if (bus_it == can_buses_.end()) {
        LOG_ERROR("CAN bus not found: {}", _info.bus_name);
        return false;
      }

      damiao_canbus::DamiaoWorkMode mode;
      if (!ParseDamiaoInitialMode(_info.initial_mode, mode)) {
        LOG_WARN("Unknown initial mode: {}, keeping current mode",
                 _info.initial_mode);
        return true;
      }

      LOG_INFO("Switching Damiao motor {} to mode: {}", _info.motor_id,
               _info.initial_mode);
      const bool sent = damiao->SwitchWorkMode(*bus_it->second, mode);
      if (sent) {
        damiao->SetWorkMode_Internal(mode);
      }
      return sent;
    } else {
      LOG_INFO("Damiao motor {} using auto-detected mode", _info.motor_id);
      return true;
    }
  }

  return false;
}

bool ArmDriverTask::ExecuteMotorCommand(
    const tele_arm_msgs::msg::MotorCommand& _cmd) {
  std::lock_guard<std::recursive_mutex> io(command_io_mutex_);
  MotorInfo* motor_info = GetMotorInfo(_cmd.motor_id);
  if (!motor_info) {
    LOG_WARN("Motor not found: {}", _cmd.motor_id);
    return false;
  }

  auto bus_it = can_buses_.find(motor_info->bus_name);
  if (bus_it == can_buses_.end()) {
    LOG_ERROR("CAN bus not found: {}", motor_info->bus_name);
    return false;
  }

  // 上层使用逻辑方向；写入物理电机前转换为电机方向。
  const double dir = static_cast<double>(motor_info->direction);

  // 所有带位置目标的模式共用配置中的输出轴位置边界。
  bool success = false;
  double final_position = 0.0;
  if (_cmd.position > motor_info->max_pos) {
    final_position = motor_info->max_pos;
  } else if (_cmd.position < motor_info->min_pos) {
    final_position = motor_info->min_pos;
  } else {
    final_position = _cmd.position;
  }

  switch (_cmd.control_mode) {
    case WorkMode::WM_IDLE:
      motor_info->device->ControlVelocity(*bus_it->second, 0.0);
      success = motor_info->device->Disable(*bus_it->second);
      break;

    case WorkMode::WM_VELOCITY:
      success = motor_info->device->ControlVelocity(*bus_it->second,
                                                    _cmd.velocity * dir);
      break;

    case WorkMode::WM_POSITION_VELOCITY:
      success = motor_info->device->ControlPosition(
          *bus_it->second, final_position * dir, std::abs(_cmd.velocity));
      break;

    case WorkMode::WM_MIT: {
      damiao_canbus::MITParam param;
      param.position = final_position * dir;
      param.velocity = _cmd.velocity * dir;
      param.kp = _cmd.kp;
      param.kd = _cmd.kd;
      param.torque = _cmd.torque * dir;
      success = motor_info->device->ControlMit(*bus_it->second, param);
      {
        std::lock_guard<std::mutex> lock(latest_commands_mutex_);
        latest_commands_.RecordMitWrite(_cmd, final_position, success,
                                        MotorCommandCache::Clock::now());
      }
    } break;

    case WorkMode::WM_TORQUE_POSITION:
      if (motor_info->motor_type.find("damiao") == 0) {
        auto damiao = std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(
            motor_info->device);
        if (damiao) {
          success = damiao->ControlTorquePosition(
              *bus_it->second, final_position * dir, _cmd.velocity_limit,
              _cmd.torque_limit);
        }
      }
      break;

    default:
      LOG_WARN("Unknown control mode: {}", _cmd.control_mode);
      break;
  }

  return success;
}

void ArmDriverTask::MotorCommandCallback(
    const tele_arm_msgs::msg::MotorCommand::SharedPtr _msg) {
  UpdateMotorCommands({*_msg});
}

void ArmDriverTask::HeadGripperControlCallback(
    const tele_arm_msgs::msg::MotorCommand::SharedPtr _msg) {
  UpdateMotorCommands({*_msg});
}

void ArmDriverTask::TailGripperControlCallback(
    const tele_arm_msgs::msg::MotorCommand::SharedPtr _msg) {
  UpdateMotorCommands({*_msg});
}

void ArmDriverTask::HeadArmControlCallback(
    const tele_arm_msgs::msg::MotorControlArray::SharedPtr _msg) {
  UpdateArmMotorCommands(_msg->commands, "head_arm", _msg->header.stamp);
}

void ArmDriverTask::TailArmControlCallback(
    const tele_arm_msgs::msg::MotorControlArray::SharedPtr _msg) {
  UpdateArmMotorCommands(_msg->commands, "tail_arm", _msg->header.stamp);
}

bool ArmDriverTask::UpdateArmMotorCommands(
    const std::vector<tele_arm_msgs::msg::MotorCommand>& _commands,
    const char* _arm_group,
    const builtin_interfaces::msg::Time& _reference_stamp) {
  // 分组消息头是运控采用的电机反馈时刻；静止保持和无时间戳旧接口兼容。
  std::optional<MotorCommandCache::Clock::time_point> reference_time;
  if ((_reference_stamp.sec != 0 || _reference_stamp.nanosec != 0) &&
      std::any_of(_commands.begin(), _commands.end(), [](const auto& _cmd) {
        return _cmd.control_mode == WM_MIT;
      })) {
    if (_reference_stamp.sec < 0 || _reference_stamp.nanosec >= 1000000000u)
      return false;
    const double age =
        (node_->now() - rclcpp::Time(_reference_stamp)).seconds();
    if (!std::isfinite(age) || age < 0. || age > .020) return false;
    reference_time =
        MotorCommandCache::Clock::now() -
        std::chrono::duration_cast<MotorCommandCache::Clock::duration>(
            std::chrono::duration<double>(age));
  }
  // 先验证整组 ID，避免部分合法命令在错误分组中被执行。
  const std::string group = std::string(_arm_group) + "_";
  for (const auto& cmd : _commands) {
    const bool in_group = cmd.motor_id.compare(0, group.size(), group) == 0;
    const std::string joint = in_group ? cmd.motor_id.substr(group.size()) : "";
    if (!in_group ||
        (joint != "j1" && joint != "j2" && joint != "j3" && joint != "j4") ||
        !GetMotorInfo(cmd.motor_id)) {
      LOG_WARN("{} command has invalid motor ID: {}", _arm_group, cmd.motor_id);
      return false;
    }
  }
  std::vector<tele_arm_msgs::msg::MotorCommand> safe_cmds;
  // 力矩阈值仅在臂分组命令入队时检查。
  for (const auto& cmd : _commands) {
    MotorInfo* info = GetMotorInfo(cmd.motor_id);
    if (info->torque_threshold > 0.0) {
      double current_torque = info->device->GetState().torque;
      if (std::abs(current_torque) > info->torque_threshold) {
        LOG_WARN(
            "{} motor {} torque {:.2f} exceeds threshold {:.2f}, "
            "disabling all arm motors and grippers",
            _arm_group, cmd.motor_id, current_torque, info->torque_threshold);
        for (auto& [motor_id, motor_info] : motors_info_) {
          if (motor_id.find("head_arm") == 0 ||
              motor_id.find("tail_arm") == 0) {
            EnableMotor(motor_id, false);
          }
        }
        EnableMotor("head_arm_gripper", false);
        EnableMotor("tail_arm_gripper", false);
        return false;
      }
    }
    safe_cmds.push_back(cmd);
  }
  if (!safe_cmds.empty()) {
    UpdateMotorCommands(safe_cmds, reference_time);
    return true;
  }
  return false;
}

bool ArmDriverTask::HoldArm(const std::string& _group, std::string& _reason) {
  std::array<std::string, 4> ids;
  for (std::size_t i = 0; i < ids.size(); ++i)
    ids[i] = _group + "_j" + std::to_string(i + 1);
  std::lock_guard<std::recursive_mutex> io(command_io_mutex_);
  std::lock_guard<std::mutex> lock(latest_commands_mutex_);
  return latest_commands_.HoldMit(
      ids, MotorCommandCache::Clock::now(),
      std::chrono::milliseconds(basic_config_.max_command_age_ms),
      hold_feedback_timeout_, _reason);
}

void ArmDriverTask::UpdateMotorCommands(
    const std::vector<tele_arm_msgs::msg::MotorCommand>& _commands,
    std::optional<MotorCommandCache::Clock::time_point> _reference_time) {
  std::lock_guard<std::recursive_mutex> io(command_io_mutex_);
  for (const auto& cmd : _commands) {
    if (!GetMotorInfo(cmd.motor_id)) {
      LOG_WARN("Motor not found: {}", cmd.motor_id);
      continue;
    }
    if (cmd.control_mode == WM_IDLE) {
      // 停止命令立即发送，防止旧缓存随后重新驱动电机。
      {
        std::lock_guard<std::mutex> lock(latest_commands_mutex_);
        latest_commands_.erase(cmd.motor_id);
      }
      if (!ExecuteMotorCommand(cmd))
        LOG_ERROR("Failed to stop motor {}", cmd.motor_id);
    } else {
      std::lock_guard<std::mutex> lock(latest_commands_mutex_);
      if (!latest_commands_.Store(cmd, MotorCommandCache::Clock::now(),
                                  _reference_time))
        LOG_WARN("Rejected invalid command for {}", cmd.motor_id);
    }
  }
}

void ArmDriverTask::EnableMotorCallback(
    const std::shared_ptr<tele_arm_msgs::srv::EnableMotor::Request> _req,
    std::shared_ptr<tele_arm_msgs::srv::EnableMotor::Response> _res) {
  if (_req->motor_id.empty()) {
    _res->success = EnableAllMotors(_req->enable);
    _res->message =
        _res->success
            ? "All motors " + std::string(_req->enable ? "enabled" : "disabled")
            : "Failed to " + std::string(_req->enable ? "enable" : "disable") +
                  " all motors";
  } else {
    std::string failure_reason;
    _res->success = EnableMotor(_req->motor_id, _req->enable, &failure_reason);
    _res->message =
        _res->success
            ? "Motor " + _req->motor_id + " " +
                  std::string(_req->enable ? "enabled" : "disabled")
            : "Failed to " + std::string(_req->enable ? "enable" : "disable") +
                  " motor " + _req->motor_id + ": " + failure_reason;
  }

  LOG_INFO("Enable motor service: {}, success={}", _res->message,
           _res->success);
}

void ArmDriverTask::SetMotorModeCallback(
    const std::shared_ptr<tele_arm_msgs::srv::SetMotorMode::Request> _req,
    std::shared_ptr<tele_arm_msgs::srv::SetMotorMode::Response> _res) {
  std::lock_guard<std::recursive_mutex> io(command_io_mutex_);
  {
    std::lock_guard<std::mutex> lock(latest_commands_mutex_);
    if (_req->motor_id.empty())
      latest_commands_.clear();
    else
      latest_commands_.erase(_req->motor_id);
  }
  MotorInfo* info = GetMotorInfo(_req->motor_id);
  if (!info) {
    _res->success = false;
    _res->message = "Motor not found: " + _req->motor_id;
    LOG_ERROR("{}", _res->message);
    return;
  }

  auto bus_it = can_buses_.find(info->bus_name);
  if (bus_it == can_buses_.end()) {
    _res->success = false;
    _res->message = "CAN bus not found: " + info->bus_name;
    LOG_ERROR("{}", _res->message);
    return;
  }

  if (info->motor_type.find("damiao") == 0) {
    auto damiao =
        std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(info->device);
    if (!damiao) {
      _res->success = false;
      _res->message = "Failed to cast motor device to DamiaoJoint";
      LOG_ERROR("{}", _res->message);
      return;
    }

    damiao_canbus::DamiaoWorkMode target_mode;
    switch (_req->mode) {
      case 4:
        target_mode = damiao_canbus::DamiaoWorkMode::MIT;
        break;
      case 3:
        target_mode = damiao_canbus::DamiaoWorkMode::POSITION_VELOCITY;
        break;
      case 2:
        target_mode = damiao_canbus::DamiaoWorkMode::VELOCITY;
        break;
      case 5:
        target_mode = damiao_canbus::DamiaoWorkMode::TORQUE_POSITION;
        break;
      default:
        _res->success = false;
        _res->message =
            "Invalid mode for Damiao motor: " + std::to_string(_req->mode);
        LOG_ERROR("{}", _res->message);
        return;
    }

    if (!damiao->SwitchWorkMode(*bus_it->second, target_mode)) {
      _res->success = false;
      _res->message = "Failed to send mode switch command to Damiao motor";
      LOG_ERROR("Failed to send mode switch command: motor={}, mode={}",
                _req->motor_id, _req->mode);
      return;
    }

    LOG_INFO(
        "Damiao motor {} mode switch command sent, waiting for feedback...",
        _req->motor_id);

    const int max_wait_ms = 500;
    const int check_interval_ms = 10;
    int waited_ms = 0;

    while (waited_ms < max_wait_ms) {
      if (waited_ms % 50 == 0 && !damiao->QueryWorkMode(*bus_it->second)) {
        LOG_WARN("Damiao motor {} mode query failed during switch confirmation",
                 _req->motor_id);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(check_interval_ms));
      waited_ms += check_interval_ms;

      if (damiao->GetWorkMode() == target_mode) {
        _res->success = true;
        _res->message = "Damiao motor mode switched successfully to mode " +
                        std::to_string(_req->mode);
        LOG_INFO(
            "Damiao motor {} mode switched successfully: mode={}, "
            "waited={}ms",
            _req->motor_id, _req->mode, waited_ms);
        return;
      }
    }

    _res->success = false;
    _res->message =
        "Mode switch timeout: command sent but target mode not confirmed "
        "within " +
        std::to_string(max_wait_ms) + "ms";
    LOG_WARN("Damiao motor {} mode switch timeout: motor={}, mode={}",
             _req->motor_id, _req->motor_id, _req->mode);

  } else {
    _res->success = false;
    _res->message = "Unknown motor type: " + info->motor_type;
    LOG_ERROR("{}", _res->message);
    return;
  }
}

void ArmDriverTask::SetMotorZeroCallback(
    const std::shared_ptr<tele_arm_msgs::srv::SetMotorZero::Request> _req,
    std::shared_ptr<tele_arm_msgs::srv::SetMotorZero::Response> _res) {
  std::lock_guard<std::recursive_mutex> io(command_io_mutex_);
  {
    std::lock_guard<std::mutex> lock(latest_commands_mutex_);
    if (_req->motor_id.empty())
      latest_commands_.clear();
    else
      latest_commands_.erase(_req->motor_id);
  }
  if (_req->motor_id.empty()) {
    // 空电机 ID 表示逐台执行写零，并汇总每台的结果。
    LOG_INFO("Setting zero position for ALL motors...");
    int success_count = 0;
    int fail_count = 0;
    std::string error_msgs;

    for (auto& pair : motors_info_) {
      auto single_req =
          std::make_shared<tele_arm_msgs::srv::SetMotorZero::Request>();
      auto single_res =
          std::make_shared<tele_arm_msgs::srv::SetMotorZero::Response>();
      single_req->motor_id = pair.first;

      SetMotorZeroCallback(single_req, single_res);
      if (single_res->success) {
        success_count++;
      } else {
        fail_count++;
        error_msgs += pair.first + ": " + single_res->message + "; ";
      }
    }

    _res->success = (fail_count == 0);
    _res->message = "Set zero for " + std::to_string(success_count) +
                    " motors, " + std::to_string(fail_count) + " failed. " +
                    error_msgs;
    LOG_INFO("{}", _res->message);
    return;
  }

  MotorInfo* info = GetMotorInfo(_req->motor_id);
  if (!info) {
    _res->success = false;
    _res->message = "Motor not found: " + _req->motor_id;
    LOG_ERROR("{}", _res->message);
    return;
  }

  auto bus_it = can_buses_.find(info->bus_name);
  if (bus_it == can_buses_.end()) {
    _res->success = false;
    _res->message = "CAN bus not found: " + info->bus_name;
    LOG_ERROR("{}", _res->message);
    return;
  }

  if (info->motor_type.find("damiao") == 0) {
    auto damiao =
        std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(info->device);
    if (!damiao) {
      _res->success = false;
      _res->message = "Failed to cast motor device to DamiaoJoint";
      LOG_ERROR("{}", _res->message);
      return;
    }

    if (!damiao->SetZero(*bus_it->second)) {
      _res->success = false;
      _res->message = "Failed to set zero for Damiao motor";
      LOG_ERROR("Failed to set zero: motor={}", _req->motor_id);
      return;
    }

    _res->success = true;
    _res->message = "Damiao motor zero position set successfully";
    LOG_INFO("Damiao motor {} zero position set successfully", _req->motor_id);

  } else {
    _res->success = false;
    _res->message = "Unknown motor type: " + info->motor_type;
    LOG_ERROR("{}", _res->message);
    return;
  }
}

void ArmDriverTask::HeartbeatCallback() {
  std::lock_guard<std::mutex> lock(motors_mutex_);

  // 只在反馈间隔较长时主动查询，并仅记录连接状态的变化。
  for (auto& [motor_id, info] : motors_info_) {
    auto bus_it = can_buses_.find(info.bus_name);
    if (bus_it == can_buses_.end()) {
      continue;
    }

    bool is_disconnected =
        (static_cast<damiao_canbus::CANDevice*>(info.device.get())
             ->GetState() == damiao_canbus::DeviceState::DISCONNECTED);

    if (info.motor_type.find("damiao") == 0) {
      auto damiao =
          std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(info.device);
      if (!damiao) {
        continue;
      }

      int64_t time_since_last = damiao->GetMillisecondsSinceLastCommunication();

      if (time_since_last >= 60) {
        damiao->ReadState(*bus_it->second);
      }

      if (is_disconnected && !info.last_disconnected_state) {
        LOG_WARN("Damiao motor {} disconnected", motor_id);
        info.last_disconnected_state = true;
      } else if (!is_disconnected && info.last_disconnected_state) {
        LOG_INFO("Damiao motor {} reconnected", motor_id);
        info.last_disconnected_state = false;
      }
    }
  }
}

}  // namespace tele_arm_driver
