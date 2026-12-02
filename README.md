# tele_arm_driver

达妙电机 ROS 2 驱动。当前 `enabled_buses` 两臂均启用：head_arm 五电机接 `can0`，tail_arm 五电机接 `can1`。完整采摘见[真机流程](../../../ws_tele_arm_mujoco/src/tele_arm_application/README.md)。

## 构建与检查

依赖 ROS 2 Humble、yaml-cpp、fmt 和 `$HOME/library/damiao_canbus`；GUI 另需 rclpy、PyYAML、PyQt5。CAN 库位置不同可在构建时加 `--cmake-args -DDAMIAO_CANBUS_DIR=/绝对路径/damiao_canbus`。

先构建主工作区，再在新终端执行；本机 `.bashrc` 已加载 ROS Humble，新环境需先 `source /opt/ros/humble/setup.bash`：

```bash
cd ~/ros_workspace/ws_tele_arm_driver
source ../ws_tele_arm_mujoco/install/setup.bash
colcon build
source install/setup.bash
ros2 run tele_arm_driver check_driver_config src/tele_arm_driver/config
```

`check_driver_config` 只读配置，成功打印 `CONFIG_OK`。两份 `tele_arm_msgs` 须一致；修改配置或脚本后重新构建。测试默认开启，离线回归见[维护说明](docs/maintenance.md#离线检查)。

## 启动与 GUI

每个运行终端先进入驱动工作区、执行 `source install/setup.bash`；按上方顺序构建后，这一行会加载两个工作区。所有真机终端使用 `ROS_DOMAIN_ID=128`、`ROS_LOCALHOST_ONLY=0`；本机新终端已有该环境，其他环境执行 `export ROS_DOMAIN_ID=128 ROS_LOCALHOST_ONLY=0`。setup 不设置域。

启动驱动：

```bash
ros2 launch tele_arm_driver start_driver.launch.py
```

**启动会设置初始模式并尝试使能已启用总线上的电机。** 默认 `setup_can=false`，使用已配置总线；`setup_can:=true` 需主机已有 `/usr/local/sbin/damiao_setup_can_auto.sh` 及对应 sudo 授权。自定义配置加 `config_dir:=/绝对路径/config`。

在 ARM64 异构大小核板卡（RK3588）上，`start_driver.launch.py` 默认通过 `cpu_affinity:=auto`（独占大核 `cpu4`）与 `rt_priority:=auto`（有权限时自动 `chrt -r 50`）保障 500 Hz 实时节拍（x86 PC 自动跳过），状态发布采用按臂 4 关节事件驱动以消除 4 ms 拍频丢帧。完整的 RK3588 系统级配置（`sysctl`、`limits.d` 实时权限、`cyclonedds.xml` 及一键安装脚本）见[RK3588 系统部署说明](docs/rk3588_system_setup.md)。

另一个已加载环境的终端可打开 GUI：

```bash
ros2 run tele_arm_driver tele_arm_control_gui.py
```

GUI 启动仅监视。选择电机、确认反馈模式，按需切模式/使能，再点“开始 / 更新持续发送”，以 50 Hz 发送已提交命令。滑块和输入只编辑目标；修改后需再次提交，不自动使能或切模式，一次只控制一个电机。运控运行期间 GUI 仅监视。

切换电机/命令模式、执行服务或正常关闭窗口时，会停止持续发送并发送 IDLE/失能；反馈超过 1000 ms 也停止并请求失能，可用 `feedback_timeout_ms` 参数调整。驱动用自定义配置时，GUI 加 `--ros-args -p config_dir:=/绝对路径/config`。

### MIT 参数整定

在调试窗口选择 J1～J4，打开 **MIT 参数整定…**。整定窗口显示所选电机的命令、反馈与曲线。确认电机侧 Kp、Kd 和前馈力矩后，点击 **开始整定**。独立启动、行程与阶跃操作、A/B 记录见[整定说明](docs/mit_tuning.md)。

## 配置与单位

[telearm_params.yaml](config/telearm_params.yaml) 保存总线、电机和原有 ROS 接口配置；运控接口参数另见下文。CAN FD 仲裁/数据速率为 1/5 Mbps，发送与发布目标频率 500 Hz，CAN 反馈超时 2000 ms，命令有效期 100 ms。

| 电机 | 物理轴 | CAN / master ID | 型号 | 默认模式 |
|---|---|---|---|---|
| head_arm_j1 | 关节1 | 1 / 17 | DM4340 | MIT |
| head_arm_j2 | 关节2 | 2 / 18 | DM4310 | MIT |
| head_arm_j3 | 关节3/4联动 | 3 / 19 | DM3507 | MIT |
| head_arm_j4 | 关节5 | 4 / 20 | DM3507 | MIT |
| head_arm_gripper | 夹爪 | 5 / 21 | DM3507 | torque_position |

tail_arm 使用与 head_arm 相同的电机拓扑、CAN/master ID 和默认模式，位于另一条总线 `can1`；两臂 CAN ID 互不冲突，因为 ID 唯一性按总线分别检查。

当前 direction 均为 1；位置、速度、力矩为电机输出轴 rad、rad/s、N·m。URDF 传动和零位换算由运控负责。力位模式的 torque_limit 是 (0,1] 归一化电流上限，0.1 表示 10%，不是 N·m。

MIT 编码 PMAX/VMAX/TMAX：J1 为 12.5/10/28，J2 为 12.5/30/10，伸缩/腕部/夹爪为 12.565999984741211/50/5；Kp/Kd 编码上限为 500/5。`protocol_limits` 仅管编解码，实际 V/A/J、PD 和前馈由运控配置决定。

正常采摘保持所有 `auto_zero=false`。启用 auto_zero 会在启动时无交互执行碰限位寻零，完整条件及人工标零见[维护说明](docs/maintenance.md)。

## 控制接口

类型来自 `tele_arm_msgs`，名称由 YAML 的 ros 段配置；驱动与 GUI 须一致。驱动支持 MIT、位置、速度和力位模式，当前采摘默认 MIT。

| 用途 | 默认名称 | 类型 |
|---|---|---|
| 单电机命令 | `/telearm/motor_cmd` | MotorCommand |
| 前/后臂命令 | `/telearm/{head,tail}_arm/motor_cmd` | MotorControlArray |
| 前/后夹爪命令 | `/{head,tail}_gripper/motor_cmd` | MotorCommand |
| 前/后臂状态 | `/telearm/{head,tail}_arm/motor_state` | ArmMotorsState |
| 前/后夹爪状态 | `/{head,tail}_gripper/motor_state` | ActuatorState |
| 使能 / 模式 / 写零 | `/telearm/enable_motor` / `set_motor_mode` / `set_motor_zero` | EnableMotor / SetMotorMode / SetMotorZero |
| 查询 MIT 参考 | `/telearm/{head,tail}_arm/motor_cmd/mit_reference` | GetMitReference |

臂分组仅接收 j1～j4，入队时检查 torque_threshold；单电机/夹爪入口不经过该检查。这不是连续力矩监视或统一错误急停。当前 `auto_disable_on_timeout=false`；速度命令过期后持续发零速度并保持使能。普通位置模式命令过期后，若真实 CAN 反馈仍新鲜且正常，驱动持续发送最后的目标位置、速度参数 0 并保持使能；反馈异常则失能。未交接的 MIT 命令过期后失能。夹爪位置/力位命令可单次下发并保持。IDLE、失能、切模式和写零清除旧命令缓存。

MIT 臂分组命令的 `header.stamp` 表示参考对应的反馈时刻；零时间戳按接收时刻处理。驱动按最后一包速度以 2 ms 步长续接位置，最多 20 ms，最终发送仍受位置限位约束。迟到命令沿用原参考时刻计算有效期；显式静止 HOLD 保持原目标，其他模式不续接。

正常关闭双臂运控时，运控先停止运动，继续发送静止 MIT 参考，再自动调用各已接入臂的 `/telearm/{head,tail}_arm/hold`（`std_srvs/srv/Trigger`）；驱动确认后运控才退出。驱动继续发送原位置目标、增益和前馈力矩，新且不同的命令恢复普通超时规则。交接要求四路反馈已使能、模式正确、无故障且新鲜；保持期间任一路反馈异常会使该电机失能。此服务不会使能电机或切换模式。未完成交接而强制终止运控，MIT 命令过期后仍会失能；驱动关闭或断电时无法保持位置。

分组状态只填 j1～j4，其余字段默认；外层 Header 是 ROS 发布时间，各电机和夹爪的 Header 是真实 CAN 状态回调的接收时间，重发缓存不更新时间戳。尚未收到采样的字段为空；连接超时可更新断联标志，但保留原采样时间。驱动另发布 `/driver_heart`。

## 可选旧版运控适配

旧版聚合接口参数集中在 [motion_interface_params.yaml](config/motion_interface_params.yaml)，由 `ParamsFactory` 从 `config_dir` 加载和校验。`arms` 下可配置 `head_arm` 和 `tail_arm`，各自带 `enabled`、`namespace` 和两个夹爪限值。当前配置启用两臂的适配，命名空间分别为 `/head_arm`、`/tail_arm`，与仿真的 `head_namespace`、`tail_namespace` 默认值一致。修改后须重启驱动。自定义配置目录须同时提供该文件和 `telearm_params.yaml`。采摘使用上文逐臂原生接口。

`motion_feedback_timeout_s` 是 `motion_interface` 下的共享参数，不属于任何单臂：它同时决定上文原生 MIT 交接与位置保持的真实 CAN 反馈判据，无论两臂是否启用适配都生效。因此它不能写成按臂字段。其余字段逐臂独立。

两臂可同时启用，各自注册一套话题并独立聚合五路反馈。已启用的两臂 `namespace` 必须互不相同（末尾斜杠不计入区别），否则配置加载失败。某臂 `enabled: true` 但该臂未在 `enabled_buses` 中启用时，驱动在初始化该适配时报错退出，错误信息指出需启用该总线或关闭该臂适配。旧版扁平单臂 schema（`motion_arm_group` 等顶层键）已废弃，残留这些键会使配置加载失败，而不是被忽略。

适配启用后，下表话题与逐臂原生接口同时可用；`<ns>` 为该臂的 `namespace`。两套命令入口共用按电机 ID 保存的最新命令缓存；同时向同一电机发命令时，后写入的命令覆盖先前命令。

| 接口 | 类型 / 用途 |
|---|---|
| `<ns>/motor_velocity_command` | MotorVelocityCommand，四电机速度；供 velocity 调用者 |
| `<ns>/gripper_motor_position_command` | GripperPositionCommand，夹爪输出轴位置 |
| `<ns>/motor_states` | MotorState，五电机真实反馈 |

**速度入口要求该臂 j1～j4 的 `initial_mode` 为 `velocity`。** 当前 `telearm_params.yaml` 两臂 j1～j4 均为 `mit`，该臂适配据此进入 MIT 模式，`motor_velocity_command` 会拒收全部命令并记录 `Rejected motor velocity command`；此时实际可用的只有 `motor_states` 聚合反馈与 `gripper_motor_position_command`。改为 `velocity` 可启用速度入口，但该臂的原生 MIT 采摘链路随之失效，两者不能同时使用。

当前采摘的 MIT 命令和状态走 `/telearm/{head,tail}_arm/motor_cmd`、`motor_state`，夹爪走 `/{head,tail}_gripper/motor_cmd`、`motor_state`。旧版聚合接口中，`motor1/motor2/extension_motor/motor5/gripper_motor` 依次对应 j1/j2/j3/j4/gripper。本接口不实现 paired 的 epoch/session/seq 协议。

四路速度须完整、名称唯一且有限。夹爪沿用力位模式 5，默认速度 3 rad/s、电流上限 0.1，由各臂的 `gripper_velocity_limit`、`gripper_current_limit` 调整，位置仍受 YAML 限位约束。

运控反馈在该臂五路真实 CAN 采样均更新后才增加 sample_id，时间戳取最早接收时刻；重复发布不刷新采样年龄，无命令时只为运控接入的电机查询反馈。默认 `motion_feedback_timeout_s=0.05`；就绪后失联、未使能、模式错误或非有限反馈会报告故障。这一 50 ms 判据独立于 CAN 的 2000 ms 超时。

`check_driver_config` 打印 `MOTION arms=<启用臂数> feedback_timeout_s=<共享超时>`，再为每个启用臂打印一行命名空间和夹爪限值，可据此离线确认双臂配置。

完整顺序为驱动 → 运控 → 采摘预检 → 单点 → 十点，见[真机流程](../../../ws_tele_arm_mujoco/src/tele_arm_application/README.md)。
