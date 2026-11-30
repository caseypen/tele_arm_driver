#ifndef TELE_ARM_DRIVER_PERIODIC_TASK_H
#define TELE_ARM_DRIVER_PERIODIC_TASK_H

#include <atomic>
#include <string>
#include <thread>
#include <vector>

namespace tele_arm_driver {

/**
 * @brief 周期任务管理器前向声明
 */
class PeriodicTaskManager;

/**
 * @brief 按指定频率执行 Run 的周期任务基类
 */
class PeriodicTask {
 public:
  /**
   * @brief 创建周期任务
   * @param _task_manager 周期任务管理器
   * @param _period 目标运行周期，单位秒
   * @param _name 任务名称
   */
  PeriodicTask(PeriodicTaskManager* _task_manager, float _period,
               std::string _name);

  /**
   * @brief 启动任务
   */
  void Start();

  /**
   * @brief 停止任务
   */
  void Stop();

  /**
   * @brief 初始化任务
   */
  virtual void Init() = 0;

  /**
   * @brief 执行任务主体
   */
  virtual void Run() = 0;

  /**
   * @brief 清理任务资源
   */
  virtual void Cleanup() = 0;

  /**
   * @brief 停止并销毁周期任务
   */
  virtual ~PeriodicTask() { Stop(); }

 protected:
  /// @brief 任务运行标志
  std::atomic<bool> running_flag_{false};

 private:
  /**
   * @brief 驱动周期任务的工作循环
   */
  void LoopFunction();

  /// @brief 目标运行周期
  float period_;
  /// @brief 任务名称
  std::string name_;
  /// @brief 周期任务工作线程
  std::thread thread_;
};

/**
 * @brief 集中启动和停止周期任务
 */
class PeriodicTaskManager {
 public:
  /**
   * @brief 创建周期任务管理器
   */
  PeriodicTaskManager() = default;

  /**
   * @brief 注册周期任务
   * @param _task 借用的任务指针，须在管理器访问期间保持有效。
   */
  void AddTask(PeriodicTask* _task);

  /**
   * @brief 启动所有任务
   */
  void StartAll();

  /**
   * @brief 停止所有任务
   */
  void StopAll();

 private:
  /// @brief 已注册的周期任务指针
  std::vector<PeriodicTask*> tasks_;
};

}  // namespace tele_arm_driver

#endif
