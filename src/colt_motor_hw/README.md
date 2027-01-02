# Colt 电机与 IMU 反馈准备

本包提供 GM8010 实机控制、反馈诊断和 ROS-control 影子接口。反馈节点通过四个线程分别管理四路 RS-485，并持续对 12 个电机发送 BRAKE 模式命令；其状态必须由使用者确认能安全进入该模式。每条总线顺序收发电机，任何反馈错误或状态超时会停止节点。节点不输出 FOC 命令；失联时不保证电机停止，需独立断电急停。

## GM8010 实机 NMPC

四路 FTDI 按 LF、LH、RF、RH 排列，每路依次访问 HAA、HFE、KFE。对应 ID 分别为 2/0/1、5/3/4、8/6/7、11/9/10。驱动按 Colt 的直接减速传动使用 SDK 的 6.33 减速比。每次收发检查报文头、CRC、ID、模式和电机错误码。估计器直接读取 12 路标定后的关节反馈和带时间戳的 H30 mini IMU。

先准备本次上电的转子零位 JSON 和相同姿态的关节标定 YAML。YAML 格式见 `config/urdf_joint_calibration.template.yaml`。模板已填入现场确认的 12 个电机到 URDF 的轴向符号。填入同一参考姿态下实际测得的 12 个 URDF 角度和 JSON 的 `timestamp_utc`（写入 `rotor_capture_timestamp_utc`），实测确认后将状态填为 `verified`。仓库中的 `approximate_unverified` 文件记录的是目测姿态。四个串口须由该节点独占，使用独立断电急停。驱动需要读写 tty 并设置 FTDI 的 `latency_timer`。本机的 tty 属于 `root:dialout`，延迟设置由 root 写入。在使用本机现有权限配置时，从已授权的终端执行 `sudo -s`、切回工作区并重新 source ROS 和 devel 环境后运行下面的 roslaunch。编译使用普通账户。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
catkin build colt_motor_hw legged_controllers --no-deps -j2 -p1
roslaunch colt_motor_hw gm8010_mpc.launch
```

默认使用 `config/crouch_reference.measured.yaml` 和工作区的 `src/motor_control/calibration/zeros.json`。两份文件须对应本次上电采集，也可通过 `joint_calibration` 和 `rotor_calibration` 显式指定。

启动后四路总线轮询 BRAKE 反馈，控制器加载为 stopped。检查 `/joint_states` 的方向和角度、`/h30/imu` 的姿态以及日志中的频率。确认承托和急停就绪后，在另一终端执行起立，这一步会给 12 个电机发送 FOC 指令。

```bash
rosservice call /controller_manager/switch_controller \
  "{start_controllers: ['controllers/legged_controller'], stop_controllers: [], strictness: 2, start_asap: true, timeout: 5.0}"
rostopic echo -n 1 /legged_robot_mpc_ready
```

起立和等待首份策略时假设四足支撑。等 `mpc_ready` 为 true 后，`rosservice call /colt_gait/set_trot true` 将固定周期 trot 排入 MPC 时间表。步态生效后 LF/RH 与 RF/LH 各支撑 0.5 s，周期为 1.0 s。估计器和 WBC 在同一策略时刻读取相位，观测的 mode 应在 9 和 6 之间切换。地面打滑或未踩实无法通过周期判断识别。运动速度由 `/cmd_vel` 给出。将速度清零并调用 `/colt_gait/set_trot false` 可返回站立。停用控制器会撤销支撑力矩，应先承托机身。

### 真机原地 trot

本功能尚未在实机动态行走中验证。先确认站立、关节标定、IMU 方向、承托和独立断电急停，保持平地和足够的活动空间；不要同时运行其他速度或步态发布程序。控制器站稳且 `/legged_robot_mpc_ready` 为 true 后，在已 source 工作空间的另一终端执行：

```bash
rosrun colt trot_forward.py --speed 0 --duration 3
```

脚本等待稳定站立后请求 trot，保持零速度直到观测到模式 9 和 6，再原地踏步 3 秒，最后请求 stance 并等待稳定。`--duration` 不包括步态切换及停止过程。终端 Ctrl+C 请求减速并切回 stance；通信或控制故障时不能保证这一过程完成。状态观测中的 mode 是**计划**接触，不表示足端实际着地。确认原地踏步可靠后，才逐步尝试小速度，例如 `--speed 0.03 --duration 3`；速度来自状态估计，不能用它代替现场观察。

### 从站立趴下

在真机启动文件中启用了 `/controllers/legged_controller/stand_down`。先停止所有速度发布、请求 stance 并等待稳定站立；例如从 trot 返回：

```bash
rosservice call /colt_gait/set_trot "data: false"
# 等待模式为 15、机器人停止运动并稳定至少 1 秒，再执行：
rosservice call /controllers/legged_controller/stand_down "{}"
rostopic echo /controllers/legged_controller/stand_down_complete
```

服务成功表示请求已排队；控制周期会再次检查是否仍然稳定。趴下目标来自本次控制器起立前记录的关节角，因此必须在机器人处于所需趴姿时启动控制器；目标在 URDF 关节限位内保留 0.05 rad 余量，与原始趴姿不一定完全相同。默认用 8 秒插值并过渡到关节 PD，完成后发布 `data: true`，控制器继续保持目标姿态，不自动停止或断电。`false` 不代表动作已经完成；若目标未达到，控制器继续保持目标并告警。此动作使用计划四足接触，尚未经过实机验证；应先在承托和独立急停可用的情况下测试。需要撤销支撑力矩时先承托机身，再停止控制器。控制器停止或重新启动后，才能重新执行起立流程。

每条总线和控制循环的目标周期均为 2 ms。NMPC 后台按 Colt 配置以 100 Hz 重新优化，控制循环每 2 ms 计算 WBC 并更新位置、速度、刚度、阻尼和前馈力矩。驱动按最新反馈估算总力矩，触及方向保护或超过请求限幅时，当前报文改发限幅后的纯力矩。电机本地 PD 在两次收发之间仍会随误差改变，软件阈值只约束计算时的请求。电机反馈或控制指令超过 30 ms 会触发闭锁和尽力制动。

驱动每五秒报告 `control_hz`、12 个 ID 中最低的有效收发率 `slowest_motor_valid_hz`、最长控制间隔 `max_control_gap_ms`、单次快照中最早和最晚电机回包的最大时差 `max_motor_rx_skew_ms`。应分别记录 BRAKE、起立和 trot 时的数据，以验证本机带载 500 Hz 及周期抖动。

## 电机与 IMU 反馈

启动 `/h30/imu` 与 `/colt/motor_rotor_states`：

```bash
source /opt/ros/noetic/setup.bash
source ~/Desktop/try_legged_control/devel/setup.bash
roslaunch colt_motor_hw feedback_and_imu.launch
```

串口需要用户读写权限。H30 mini 在 Jetson 上默认使用 `/dev/ttyTHS0`；四个 FTDI 通道使用当前设备序列号对应的 `/dev/serial/by-id` 路径。节点会尝试临时设置 FTDI 零延迟；串口节点权限与 sysfs 配置权限都需要满足，否则启动失败。退出时尝试恢复，进程被强制结束或设备移除时不保证恢复。不要同时运行其他访问相同串口的程序。

`/colt/motor_rotor_states` 是 `sensor_msgs/JointState` 格式，但位置、速度、力矩分别是 SDK 转子侧 rad、rad/s、N·m；它不是 URDF 关节状态，不得直接用于控制器。12 个电机全部有新鲜反馈时才发布，时间戳是聚合发布时刻，不是每个电机的测量时刻。

H30 mini 安装角由 `legged_hw/config/h30_imu.yaml` 设置；当前默认是零旋转，必须与实物安装核对。上电后旋转编码器参考可能变化，按 `src/motor_control/README.md` 重新记录机械零点。本包使用官方 Unitree SDK 的预编译库和头文件，保存在 `vendor/unitree_actuator_sdk`，版本及许可见该目录。

构建：

```bash
source /opt/ros/noetic/setup.bash
catkin build colt_motor_hw --no-deps -j2 -p1
```

进阶实机控制仍需逐关节校验 URDF 角度零位与轴向、速度和力矩换算、命令限幅及断连处理，以及无足端传感器时的状态估计验证。传感器数据正常并不意味着具备实机站立条件。

## 电机反馈诊断

`FourLegRuntime.h` 是可注入模拟总线的四线程运行原型：在模拟中验证了默认 BRAKE、每关节命令合成和限幅、命令超时闭锁、单总线故障后四腿尽力发送 BRAKE。它不注册 ROS 控制器，也不包含实际电机 FOC 发送路径。`colt_brake_runtime` 是使用 `BrakeOnlyRuntimeBus.h` 的实体总线诊断节点，会拒绝任何非 BRAKE 命令，每五秒报告每个电机的累计有效反馈频率，发布 `/colt/brake_runtime_rotor_states`；它尚未经真实电机运行验证。四路线程出现故障时，其他线程可能已在一次收发中；失联电机是否停止无法由软件保证。不要同时用现有反馈节点和任何其他程序访问同一个串口。

`HybridCommand.h` 独立验证了 PD 与前馈合成、按配置限制输出侧请求、方向性阻止关节压向机械限位，以及转子侧前馈转换。它尚未接入电机；即使将来接入，也只是依赖反馈的主机软件命令限制，不是电机硬件瞬时力矩限制。

记录机械零点时的姿态并非 URDF 全零姿态，也不能直接假定为 Gazebo 生成模型时的初始角度。`config/urdf_joint_calibration.template.yaml` 列出 12 个待测 URDF 角和转子到 URDF 方向；模板中所有值都故意留空，当前不被反馈节点或控制器读取。测量值必须与转子零点在同一实体姿态下采集并逐项核对。

`config/crouch_reference.candidate.yaml` 保存操作者在 Gazebo 中目测匹配的参考关节角，状态是未验证候选，不能作为运动控制的依据。操作者确认四个 KFE 在参考姿态达到机械下限，因此 URDF 下限设为 −2.72 rad；在这项限位附近禁止继续向更负角度驱动。其余关节角仍是近似值。`colt_joint_preview` 仅在操作者明确确认转子采样与该实体姿态对应时，将转子数据转换为 `/colt/joint_states_preview`；该话题仅供人工核对，不是控制器输入。每次重新采集转子零点后，需先确认实体处在此参考姿态，再执行 `python3 -B src/motor_control/bind_crouch_reference.py --confirm-same-reference-pose`；预览节点会检查捕获时间戳匹配，避免不经确认地将新旧记录配对。这不能检测电机采样后单独断电，必须遵守每次上电重新采集的流程。
