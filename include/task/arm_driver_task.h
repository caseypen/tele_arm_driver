#ifndef ARM_DRIVER_TASK_H
#define ARM_DRIVER_TASK_H

#include <memory>
#include <array>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <array>
#include <chrono>
#include <std_srvs/srv/trigger.hpp>
#include <tele_arm_msgs/msg/actuator_state.hpp>
#include <tele_arm_msgs/msg/arm_motors_state.hpp>
#include <tele_arm_msgs/msg/motor_command.hpp>
#include <tele_arm_msgs/msg/motor_control_array.hpp>
#include <tele_arm_msgs/srv/enable_motor.hpp>
#include <tele_arm_msgs/srv/set_motor_mode.hpp>
#include <tele_arm_msgs/srv/set_motor_zero.hpp>
#include <thread>
#include <unordered_map>
#include <vector>

#include "periodic_task.h"
#include "task/control_interface.h"
#include "utils/config_definition.h"
#include "utils/motor_command_cache.h"

namespace tele_arm_driver {
/**
 * @brief 负责电机控制、CAN 通信和状态发布的周期任务
 */
class ArmDriverTask : public PeriodicTask {
  friend class ControlInterface;

 public:
  /// @brief 电机驱动任务智能指针类型
  typedef std::shared_ptr<ArmDriverTask> Ptr;

  /**
   * @brief 创建电机驱动任务并关联 CAN 总线
   * @param _task_manager 周期任务管理器
   * @param _name 任务名称
   * @param _can_buses 已初始化的 CAN 总线
   * @details 借用总线指针；总线必须存活至任务停止且 CAN 回调退出。
   */
  ArmDriverTask(
      PeriodicTaskManager* _task_manager, std::string _name,
      std::unordered_map<std::string, damiao_canbus::CANBus*> _can_buses);

  /**
   * @brief 停止电机驱动任务
   */
  ~ArmDriverTask() override { Stop(); }

  /**
   * @brief 设置 ROS 节点
   * @param _node 驱动任务使用的 ROS 节点
   */
  void SetNode(rclcpp::Node::SharedPtr _node) { node_ = _node; }

  /**
   * @brief 初始化
   * @throws std::runtime_error 电机初始化失败。
   * @throws std::invalid_argument 运控接口电机或启动模式配置无效。
   */
  void Init() override;

  /**
   * @brief 运行
   */
  void Run() override;

  /**
   * @brief 清理
   */
  void Cleanup() override;

  /**
   * @brief 电机初始化
   * @return 全部电机初始化成功时返回 true
   */
  bool InitializeMotors();

 private:
  /**
   * @brief 创建电机
   * @param _info 电机配置
   * @param _bus 电机所属的 CAN 总线
   * @return 创建的电机设备
   */
  std::shared_ptr<damiao_canbus::JointDevice> CreateMotor(
      const MotorInfo& _info, damiao_canbus::CANBus& _bus);

  /**
   * @brief 按电机 ID 查找电机配置
   * @param _motor_id 电机 ID
   * @return 找到的配置指针；不存在时返回空指针
   * @details 返回内部借用指针，初始化后使用，不能跨任务销毁保留。
   */
  MotorInfo* GetMotorInfo(const std::string& _motor_id);

  /**
   * @brief 将 CAN 电机反馈转换为 ROS 状态消息
   * @param _motor_id 电机 ID
   * @param _state CAN 电机反馈
   * @return ROS 电机状态消息
   */
  tele_arm_msgs::msg::ActuatorState ConvertToMotorState(
      const std::string& _motor_id, const damiao_canbus::JointState& _state);

  /**
   * @brief 注册通用控制话题和服务
   */
  void RegisterPubSub();

  /**
   * @brief 校验并更新臂分组命令
   * @param _commands 分组中的电机命令
   * @param _arm_group 机械臂分组名称
   * @param _reference_stamp 原始反馈的 ROS 时间戳；全零表示沿用接收时刻。
   * @return 分组命令通过校验并入队时返回 true
   */
  bool UpdateArmMotorCommands(
      const std::vector<tele_arm_msgs::msg::MotorCommand>& _commands,
      const char* _arm_group,
      const builtin_interfaces::msg::Time& _reference_stamp =
          builtin_interfaces::msg::Time{});

  /**
   * @brief 按配置频率发布电机状态
   */
  void StatePublishThread();

  /**
   * @brief 处理任务心跳
   */
  void HeartbeatCallback();

  /**
   * @brief 发布当前电机反馈
   */
  void PublishMotorStates();
  void PublishMotorStatesMask(std::uint8_t _mask);

  /**
   * @brief 按总线频率发送缓存命令
   * @param _bus_name CAN 总线名称
   */
  void BusSendThread(const std::string& _bus_name);

  /**
   * @brief 使能或失能指定电机
   * @param _motor_id 电机 ID
   * @param _enable 为 true 时使能，为 false 时失能
   * @param _failure_reason 可选的失败原因输出
   * @return 操作成功时返回 true
   */
  bool EnableMotor(const std::string& _motor_id, bool _enable,
                   std::string* _failure_reason = nullptr);

  /**
   * @brief 使能或失能所有已配置电机
   * @param _enable 为 true 时使能，为 false 时失能
   * @return 全部电机操作成功时返回 true
   */
  bool EnableAllMotors(bool _enable);

  /**
   * @brief 处理单电机命令
   * @param _msg 收到的电机命令
   */
  void MotorCommandCallback(
      const tele_arm_msgs::msg::MotorCommand::SharedPtr _msg);

  /**
   * @brief 处理前夹爪命令
   * @param _msg 收到的前夹爪命令
   */
  void HeadGripperControlCallback(
      const tele_arm_msgs::msg::MotorCommand::SharedPtr _msg);

  /**
   * @brief 处理后夹爪命令
   * @param _msg 收到的后夹爪命令
   */
  void TailGripperControlCallback(
      const tele_arm_msgs::msg::MotorCommand::SharedPtr _msg);

  /**
   * @brief 处理前臂分组命令
   * @param _msg 收到的前臂分组命令
   */
  void HeadArmControlCallback(
      const tele_arm_msgs::msg::MotorControlArray::SharedPtr _msg);

  /**
   * @brief 处理后臂分组命令
   * @param _msg 收到的后臂分组命令
   */
  void TailArmControlCallback(
      const tele_arm_msgs::msg::MotorControlArray::SharedPtr _msg);

  /**
   * @brief 更新单电机命令缓存
   * @param _commands 待缓存的电机命令
   * @param _reference_time MIT 原参考的单调时钟时刻；缺省使用接收时刻。
   * @details 内部按 command_io_mutex_、latest_commands_mutex_ 的顺序加锁。
   */
  void UpdateMotorCommands(
      const std::vector<tele_arm_msgs::msg::MotorCommand>& _commands,
      std::optional<MotorCommandCache::Clock::time_point> _reference_time = {});

  /**
   * @brief 将四路静止 MIT 命令交接给驱动持续发送。
   * @param _group 机械臂分组名称。
   * @param _reason 接收交接结果或失败原因。
   * @return 四路命令与反馈全部通过验证时返回 true。
   * @details 内部先锁定命令 IO，再锁定缓存，防止交接与停止操作交错。
   */
  bool HoldArm(const std::string& _group, std::string& _reason);

  /**
   * @brief 响应电机使能服务
   * @param _req 使能服务请求
   * @param _res 使能服务响应
   */
  void EnableMotorCallback(
      const std::shared_ptr<tele_arm_msgs::srv::EnableMotor::Request> _req,
      std::shared_ptr<tele_arm_msgs::srv::EnableMotor::Response> _res);

  /**
   * @brief 响应电机模式切换服务
   * @param _req 模式切换服务请求
   * @param _res 模式切换服务响应
   */
  void SetMotorModeCallback(
      const std::shared_ptr<tele_arm_msgs::srv::SetMotorMode::Request> _req,
      std::shared_ptr<tele_arm_msgs::srv::SetMotorMode::Response> _res);

  /**
   * @brief 响应电机写零服务
   * @param _req 写零服务请求
   * @param _res 写零服务响应
   */
  void SetMotorZeroCallback(
      const std::shared_ptr<tele_arm_msgs::srv::SetMotorZero::Request> _req,
      std::shared_ptr<tele_arm_msgs::srv::SetMotorZero::Response> _res);

  /**
   * @brief 设置指定电机的启动模式
   * @param _info 电机配置
   * @return 模式设置成功时返回 true
   */
  bool SetMotorInitialMode(const MotorInfo& _info);

  /**
   * @brief 接收线程启动后确认初始模式
   */
  void StabilizeInitialModesAfterRxStart();

  /**
   * @brief 将配置中的初始模式解析为达妙模式
   * @param _initial_mode 配置中的模式名称
   * @param _mode 解析后的达妙模式
   * @return 模式名称有效时返回 true
   */
  bool ParseDamiaoInitialMode(const std::string& _initial_mode,
                              damiao_canbus::DamiaoWorkMode& _mode) const;

  /**
   * @brief 执行单条电机控制命令
   * @param _cmd 待发送的电机命令
   * @return 命令执行成功时返回 true
   */
  bool ExecuteMotorCommand(const tele_arm_msgs::msg::MotorCommand& _cmd);

  /**
   * @brief 查找持有指定电机的运控接口
   * @param _motor_id 电机 ID
   * @return 命中的运控接口；没有接口持有该电机时返回空指针
   * @details 返回内部借用指针，仅在本任务存活期间有效。
   */
  ControlInterface* FindInterfaceForMotor(const std::string& _motor_id);

 private:
  /// @brief 驱动任务使用的 ROS 节点
  rclcpp::Node::SharedPtr node_;
  /// @brief 各已启用机械臂的可选运控话题适配器
  std::vector<std::unique_ptr<ControlInterface>> control_interfaces_;
  /// @brief 保持状态允许的真实 CAN 反馈最大年龄，单位秒。
  std::chrono::duration<double> hold_feedback_timeout_{0.05};
  /// @brief 前臂与后臂的静止 MIT 命令交接服务。
  std::array<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr, 2>
      hold_services_;
  std::array<rclcpp::Service<tele_arm_msgs::srv::GetMitReference>::SharedPtr, 2>
      reference_services_;
  /// @brief 前夹爪状态发布器
  rclcpp::Publisher<tele_arm_msgs::msg::ActuatorState>::SharedPtr
      head_gripper_state_pub_;
  /// @brief 后夹爪状态发布器
  rclcpp::Publisher<tele_arm_msgs::msg::ActuatorState>::SharedPtr
      tail_gripper_state_pub_;
  /// @brief 前臂状态发布器
  rclcpp::Publisher<tele_arm_msgs::msg::ArmMotorsState>::SharedPtr
      head_arm_state_pub_;
  /// @brief 后臂状态发布器
  rclcpp::Publisher<tele_arm_msgs::msg::ArmMotorsState>::SharedPtr
      tail_arm_state_pub_;

  /// @brief 单电机命令订阅器
  rclcpp::Subscription<tele_arm_msgs::msg::MotorCommand>::SharedPtr
      motor_cmd_sub_;
  /// @brief 前夹爪命令订阅器
  rclcpp::Subscription<tele_arm_msgs::msg::MotorCommand>::SharedPtr
      head_gripper_cmd_sub_;
  /// @brief 后夹爪命令订阅器
  rclcpp::Subscription<tele_arm_msgs::msg::MotorCommand>::SharedPtr
      tail_gripper_cmd_sub_;
  /// @brief 前臂分组命令订阅器
  rclcpp::Subscription<tele_arm_msgs::msg::MotorControlArray>::SharedPtr
      head_arm_cmd_sub_;
  /// @brief 后臂分组命令订阅器
  rclcpp::Subscription<tele_arm_msgs::msg::MotorControlArray>::SharedPtr
      tail_arm_cmd_sub_;

  /// @brief 电机使能服务
  rclcpp::Service<tele_arm_msgs::srv::EnableMotor>::SharedPtr enable_motor_srv_;
  /// @brief 电机模式切换服务
  rclcpp::Service<tele_arm_msgs::srv::SetMotorMode>::SharedPtr
      set_motor_mode_srv_;
  /// @brief 电机写零服务
  rclcpp::Service<tele_arm_msgs::srv::SetMotorZero>::SharedPtr
      set_motor_zero_srv_;
  /// @brief 心跳包
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;

  /// @brief 机械臂基础参数
  ArmBasicConfig basic_config_;

  /// @brief 电机参数
  std::unordered_map<std::string, MotorInfo> motors_info_;
  /// @brief 借用的 CAN 总线，由 DriverManager 持有并管理生命周期。
  std::unordered_map<std::string, damiao_canbus::CANBus*> can_buses_;
  /// @brief bus线程
  std::unordered_map<std::string, std::thread> bus_send_threads_;
  /// @brief 最新命令缓存（ROS 回调写入，bus 发送线程读取）
  MotorCommandCache latest_commands_;

  /// @brief 状态发布线程
  std::thread state_publish_thread_;
  /// @brief 保护命令及反馈缓存；与 IO 锁同时使用时后获取此锁。
  std::mutex latest_commands_mutex_;
  std::condition_variable state_publish_cv_;
  std::array<std::uint8_t, 2> arm_rx_mask_{0, 0};
  std::uint8_t pending_publish_mask_{0};
  /// @brief 串行化命令发送与停止、切模式和写零操作
  std::recursive_mutex command_io_mutex_;
  /// @brief 电机锁
  std::mutex motors_mutex_;

  /// @brief 初始化标志
  bool initialized_flag_;
  /// @brief 线程开始标志
  std::atomic<bool> start_thread_flag_;
};
}  // namespace tele_arm_driver

#endif
