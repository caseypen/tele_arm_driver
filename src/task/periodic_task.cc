#include "task/periodic_task.h"

#include <errno.h>
#include <sched.h>
#include <string.h>
#include <sys/timerfd.h>
#include <unistd.h>

#include <cmath>
#include <utility>

#include "utils/logger.h"

namespace tele_arm_driver {

PeriodicTask::PeriodicTask(PeriodicTaskManager* _task_manager, float _period,
                           std::string _name)
    : period_(_period), name_(std::move(_name)) {
  _task_manager->AddTask(this);
}

void PeriodicTask::Start() {
  if (running_flag_) {
    LOG_INFO("[PeriodicTask] Tried to start {} but it was already running!\n",
             name_);
    return;
  }

  Init();
  running_flag_ = true;
  thread_ = std::thread(&PeriodicTask::LoopFunction, this);
}

void PeriodicTask::Stop() {
  if (!running_flag_.exchange(false)) {
    LOG_INFO("[PeriodicTask] Tried to stop {} but it wasn't running!\n", name_);
    return;
  }
  LOG_INFO("[PeriodicTask] Waiting for {} to stop...\n", name_);
  if (thread_.joinable()) {
    thread_.join();
  }
  LOG_INFO("[PeriodicTask] Done!\n");
  Cleanup();
}

void PeriodicTask::LoopFunction() {
  // timerfd 维持固定周期。
  int seconds = (int)period_;
  int nanoseconds = (int)(1e9 * std::fmod(period_, 1.f));
  // 时钟对时间的测量始于系统启动
  auto timer_fd = timerfd_create(CLOCK_MONOTONIC, 0);
  itimerspec timer_spec;
  timer_spec.it_interval.tv_sec = seconds;
  timer_spec.it_value.tv_sec = seconds;
  timer_spec.it_value.tv_nsec = nanoseconds;
  timer_spec.it_interval.tv_nsec = nanoseconds;
  timerfd_settime(timer_fd, 0, &timer_spec, nullptr);

  // 设置实时调度策略以提升控制精度（需 PREEMPT_RT 内核）
  struct sched_param param;
  param.sched_priority = 80;  // 1-99，越高优先级越高
  if (sched_setscheduler(0, SCHED_FIFO, &param) == 0) {
    LOG_INFO("[PeriodicTask] {} running with SCHED_FIFO priority {}\n", name_,
             param.sched_priority);
  } else {
    LOG_INFO(
        "[PeriodicTask] {}: SCHED_FIFO failed ({}), running with default "
        "scheduler. Consider: chrt -f 80 <cmd> or run as root\n",
        name_, strerror(errno));
  }

  unsigned long long missed = 0;

  LOG_INFO("[PeriodicTask] Start {} ({} s, {} ns)\n", name_, seconds,
           nanoseconds);
  while (running_flag_) {
    Run();
    int m = read(timer_fd, &missed, sizeof(missed));
    (void)m;
  }
  close(timer_fd);
  LOG_INFO("[PeriodicTask] {} has stopped!\n", name_);
}

void PeriodicTaskManager::AddTask(PeriodicTask* _task) {
  tasks_.push_back(_task);
}

void PeriodicTaskManager::StartAll() {
  for (auto& task : tasks_) {
    task->Start();
  }
}

void PeriodicTaskManager::StopAll() {
  for (auto& task : tasks_) {
    task->Stop();
  }
}

}  // namespace tele_arm_driver
