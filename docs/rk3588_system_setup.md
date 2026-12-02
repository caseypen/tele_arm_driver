# ARM（RK3588）端侧系统配置与实时调度说明

本文档归档双臂采摘系统在 ARM64 异构大小核板卡（RK3588，4×Cortex-A55 + 4×Cortex-A76，实机验证平台 `Linux 6.1.84 aarch64`）上的全部系统级配置、一键部署脚本与 8 核调度架构。对应配置文件模板统一维护在 [config/system](../config/system/)，一键安装脚本见 [scripts/setup_rk3588_system.sh](../scripts/setup_rk3588_system.sh)。

---

## 1. 一键安装系统级配置（新板卡初始化）

在 RK3588 板卡上执行：

```bash
cd ~/ros_workspace/ws_tele_arm_driver/src/tele_arm_driver
sudo ./scripts/setup_rk3588_system.sh cat
```

脚本会幂等完成以下 3 组系统文件部署：

1. **内核网络与 DDS 缓冲区**：安装 [10-cyclone-max.conf](../config/system/10-cyclone-max.conf) 至 `/etc/sysctl.d/10-cyclone-max.conf`（并清理旧重复文件 `90-cyclonedds-buffers.conf`），执行 `sysctl --system`：
   - `net.core.rmem_max = 2147483647`
   - `net.core.wmem_max = 16777216`
   - `net.ipv4.ipfrag_time = 3`
   - `net.ipv4.ipfrag_high_thresh = 134217728`
2. **用户态实时调度权限**：
   - 安装 [99-tele-arm-rt.conf](../config/system/99-tele-arm-rt.conf) 至 `/etc/security/limits.d/99-tele-arm-rt.conf`（对 SSH / PAM 登录会话生效：`rtprio 80`、`nice -20`）；
   - 安装 [99-tele-arm-rt-systemd.conf](../config/system/99-tele-arm-rt-systemd.conf) 至 `/etc/systemd/user.conf.d/99-tele-arm-rt.conf`（对图形桌面 `systemd --user` 终端生效）。
3. **CycloneDDS 配置**：安装 [cyclonedds.xml](../config/system/cyclonedds.xml) 至 `~/.ros/cyclonedds.xml`（`10MB` 收发缓冲、`WhcHigh=5MB`、`HeartbeatInterval=100ms`、`<Domain Id="1">`）。

> **域对齐提醒**：确保 `~/.bashrc` 中的 `ROS_DOMAIN_ID` 与 `~/.ros/cyclonedds.xml` 的 `<Domain Id="...">` 一致（否则 CycloneDDS 会静默跳过 XML 配置并回退至默认 212 KB 缓冲）：
> ```bash
> export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
> export CYCLONEDDS_URI=file://$HOME/.ros/cyclonedds.xml
> export ROS_DOMAIN_ID=1
> ```

---

## 2. 硬件与内核前提核验

- **CPU 调频策略**：确认全部 8 核 `scaling_governor` 为 `performance`（A55 `1.80 GHz`、A76 `2.256 GHz`），避免 `schedutil` 降频导致唤醒抖动。
- **内核启动参数**：板端已启用 `rcupdate.rcu_expedited=1 rcu_nocbs=all`。
- **USB-CAN 接口（`can0` / `can1`）**：KCAN-USB FD，CAN-FD `1 Mbps / 5 Mbps`、`sample-point 0.750`、`qlen 200`、`mtu 72`、`restart-ms 1000`；USB 中断（`ehci_hcd:usb5`）默认落在 `cpu0`，不与业务计算进程争核。
- **实时权限生效验证**：新开终端（或图形桌面旧终端内执行 `su - cat`）后运行：
  ```bash
  ulimit -r -e
  # 期望：real-time priority (-r) 80，scheduling priority (-e) 40
  ```

---

## 3. RK3588 8 核大小核自动绑核与实时调度架构

驱动、运控、规划/守卫及采摘应用均内置了 **ARM64（`aarch64`）异构大小核自动检测**，在 RK3588 上无需手动 `taskset` 或 `chrt`，在 x86_64 PC 上自动跳过无副作用：

| CPU 核 | 架构 | 归属节点 / 线程 | 调度策略 | 设计意图 |
|---|---|---|---|---|
| `cpu0` | A55 小核 | USB-CAN 硬件中断（`ehci_hcd:usb5`） | 内核 IRQ | 不绑计算进程，专保 CAN 总线中断 |
| `cpu1,2,3` | 3×A55 小核 | `pick` 调度/录包（`NI=0`）+ `collision_guard` 终端后缀线程 `ValidateTerminalSuffix`（`NI=10`） | `SCHED_OTHER` | 盘活空闲小核，隔离非关键路径突发计算 |
| `cpu4` | A76 大核 | `tele_arm_driver`（独占，防止 EAS 降核至 A55） | **`SCHED_RR 50`** | 最高实时优先级，确保 500 Hz CAN 收发零停顿 |
| `cpu5` | A76 大核 | `dual_arm_control_node`（独占） | **`SCHED_RR 45`** | 次高实时优先级，确保 500 Hz 双臂配对控制零停顿 |
| `cpu7` | A76 大核 | `collision_guard_node` 100 Hz 锁相守卫主循环（独占） | **`SCHED_RR 40`** | 实时安全守卫免疫 `top`/SSH/桌面抢占；后台线程在线程内主动切回 `SCHED_OTHER` |
| `cpu4,5,6,7` | 4×A76 大核 | `dual_arm_planning_node` + `collision_guard` 候选/活动预检 `ValidateCandidates` / `validation_worker_` | `SCHED_OTHER (NI=0)` | 受 `RR 50/45/40` 兜底前提下复用 4 大核空闲算力，跑满 `validate_nominal_stops` 的 4 线程并行校验（无 RT 权限时自动保守回落 `cpu1,2,3,6`） |

### 各节点支持的可选覆写参数（默认 `auto`）
- `tele_arm_driver/launch/start_driver.launch.py`：`cpu_affinity:=auto|none|<list>`、`rt_priority:=auto|0|none|<1-80>`
- `tele_arm_control/launch/dual_arm_control.launch.py`：`cpu_affinity:=auto|none|<list>`、`rt_priority:=auto|0|none|<1-80>`
- `tele_arm_planning/launch/dual_arm_planning.launch.py`：`planner_cpu_affinity`、`guard_cpu_affinity`、`guard_rt_priority`、`guard_worker_cpu_affinity`、`guard_suffix_cpu_affinity`

---

## 4. 端侧四终端启动与实时状态核验

启动前确保每个终端均已生效 `ulimit -r == 80` 且 `ROS_DOMAIN_ID == 1`：

```bash
# 终端 A（驱动，自动 cpu4 + RR 50）
source ~/ros_workspace/ws_tele_arm_driver/install/setup.bash
ros2 launch tele_arm_driver start_driver.launch.py

# 终端 B（运控，自动 cpu5 + RR 45）
source ~/ros_workspace/ws_tele_arm_project/install/setup.bash
ros2 launch tele_arm_control dual_arm_control.launch.py

# 终端 C（规划 cpu4-7 + 守卫 cpu7 RR 40；实机推荐 limit_scale:=0.8 留足 MIT 跟踪裕量）
source ~/ros_workspace/ws_tele_arm_project/install/setup.bash
ros2 launch tele_arm_planning dual_arm_planning.launch.py   limit_scale:=0.8 reference_velocity_scales:='[1.0,1.0,1.0,1.0]'

# 终端 D（采摘执行，自动 cpu1-3）
source ~/ros_workspace/ws_tele_arm_project/install/setup.bash
ros2 run tele_arm_application pick --execute --case all --arm both --coordination predictive_overlap --record-feedback
```

核验绑核与实时调度是否全部生效：

```bash
ps -eo pid,psr,cls,rtprio,ni,pcpu,comm | grep -E 'PID|tele_arm_driver|dual_arm_contro|dual_arm_planni|collision_guard'
# 期望看到：
#   tele_arm_driver  psr=4 cls=RR rtprio=50
#   dual_arm_contro  psr=5 cls=RR rtprio=45
#   dual_arm_planni  psr=4..7 cls=TS
#   collision_guard  psr=7 cls=RR rtprio=40
```

> 实机验收基准（RK3588 + `limit_scale:=0.8` + `predictive_overlap`）：连续 20/20 通过，全程 500 Hz 帧间隔 `p50=2.001 ms / p99=2.26–2.30 ms / >4.5 ms 停顿 0 次`，4 核并行规划 `p50=102 ms`、候选预检 `p50=91 ms`，分段贴边 `4/4` 全命中，总耗时 `36.86 s`。
