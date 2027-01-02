# Jetson 实机控制流程

本文记录 Jetson Orin Nano Super 8 GB、Ubuntu 20.04 和 ROS Noetic 环境下的 GM8010 实机控制流程，包括电机参考值采集、模型准备、BRAKE 待机、起立、MPC 站立、trot 和趴下。

## 1. 硬件和端口

H30 IMU 使用 `/dev/ttyTHS0`，波特率为 460800。四路 USB 转 RS-485 各由一个线程管理，每路依次访问一条腿的三个 GO-M8010-6 电机：

| USB 通道 | 腿 | HAA | HFE | KFE |
| --- | --- | ---: | ---: | ---: |
| if00 | LF | 2 | 0 | 1 |
| if01 | LH | 5 | 3 | 4 |
| if02 | RF | 8 | 6 | 7 |
| if03 | RH | 11 | 9 | 10 |

当前配置使用 `/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0` 至 `if03-port0`。更换转换器或接线后须重新核对路径和 ID。不同程序不能同时访问同一电机串口。

12 电机的转子反馈在从输出轴正面观察的逆时针方向增大。转子正方向到 URDF 关节正方向的系数为 LF `+,+,+`、LH `-,+,+`、RF `+,-,-`、RH `-,-,-`；顺序均为 HAA、HFE、KFE。趴姿下四个 KFE 靠近机械下限，不得强行向限位外运动。

机器人需要稳定承托，并配备能够立即切断电机电源的独立急停。BRAKE 是发送给电机的模式命令；失联或进程异常退出时不能保证电机收到该命令。关闭电机电源后，关节可能在重力作用下移动。

## 2. 构建

项目内包含官方 Unitree SDK 对应的 ARM64 库。若代码未编译或更新过，请执行：

```bash
cd ~/Desktop/try_legged_control
source /opt/ros/noetic/setup.bash
catkin build colt_motor_hw legged_controllers --no-deps -j2 -p1
cmake -S src/motor_control -B src/motor_control/build
cmake --build src/motor_control/build -j2
```

本流程假定 ROS Noetic 和该工作空间的其他依赖已经安装、构建。`src/motor_control/build` 是被 Git 忽略的构建目录，重新克隆仓库后需要重新编译。

## 3. 每次电机上电后记录参考位置

上电后转子读数的参考可能变化。将机器人恢复到之前记录并与候选 URDF 角配对的**相同趴姿**，12 个关节保持静止，确认没有其他程序占用电机串口。然后执行：

```bash
cd ~/Desktop/try_legged_control
sudo python3 -B src/motor_control/refresh_zero.py --confirm-all-at-zero
```

该程序使用四个线程并行采集四条腿，每路串口在采集期间保持打开。同一条腿的三个电机依次发送 BRAKE，每个电机取得五次有效反馈；单次收发失败时最多尝试三次，并输出失败细节。只有 12 个电机全部采集成功且位置波动满足检查，才更新 `src/motor_control/calibration/zeros.json` 并备份原文件。若采集失败，原参考文件保持不变。

**仅在确认这次采集与候选 URDF 趴姿对应同一实体姿态时**，执行配对：

```bash
python3 -B src/motor_control/bind_crouch_reference.py --confirm-same-reference-pose
```

上述配对脚本只更新候选文件，供关节预览使用。实机控制默认读取 `src/colt_motor_hw/config/crouch_reference.measured.yaml`，该文件记录了操作者确认的 12 个实测角及电机方向。

当本次转子采集确实是在这组实测角对应的同一实体趴姿下完成时，将新采集的时间写入实测文件。下面的命令只更新时间字段，不改变角度和方向：

```bash
python3 - <<'PY'
import json
import re
from pathlib import Path

capture = json.loads(Path('src/motor_control/calibration/zeros.json').read_text())
reference = Path('src/colt_motor_hw/config/crouch_reference.measured.yaml')
text, count = re.subn(
    r'^rotor_capture_timestamp_utc:.*$',
    'rotor_capture_timestamp_utc: "{}"'.format(capture['timestamp_utc']),
    reference.read_text(), flags=re.MULTILINE)
if count != 1:
    raise RuntimeError('实测参考文件中的采集时间字段不唯一')
reference.write_text(text)
print('实测趴姿已配对采集时间:', capture['timestamp_utc'])
PY
```

若实体姿态与实测参考姿态不同，应先恢复到同一姿态并重新采集，或重新测量并更新对应关节角。驱动启动时会检查两份文件的采集时间是否一致。

候选文件中的参考角是此前在 Gazebo 中目测近似匹配得到的，不是经仪器精确测量的 URDF 角。机械参考位置也不是全部关节的 URDF 零角。代码无法自动检测电机单独断电；电机再次上电后要重新采集。不要把运动后的位置直接登记为此前趴姿参考。

## 4. 启动 12 电机和 IMU 反馈

### 终端 1：ROS master

```bash
source /opt/ros/noetic/setup.bash
roscore
```

保持运行；若已有 ROS master，不重复启动。

### 终端 2：反馈节点

```bash
cd ~/Desktop/try_legged_control
sudo bash -c 'source /opt/ros/noetic/setup.bash && \
source /home/eiydh/Desktop/try_legged_control/devel/setup.bash && \
exec roslaunch colt_motor_hw feedback_and_imu.launch \
  enable_preview:=true confirm_reference_pair:=true'
```

保持运行。该节点四线程管理四路总线，持续发送 BRAKE 命令；`/colt/motor_rotor_states` 为 SDK 转子侧数据，`/colt/joint_states_preview` 是按候选参考角换算的关节预览。H30 发布 `/h30/imu`。

### 终端 3：检查数据

```bash
source /opt/ros/noetic/setup.bash
source ~/Desktop/try_legged_control/devel/setup.bash
timeout 5 rostopic echo -n 1 /colt/joint_states_preview
timeout 5 rostopic echo -n 1 /h30/imu
```

确认 12 个关节和 IMU 都有数据，且 IMU 的 `frame_id` 为 `base_imu`。预览中关节速度存在静止噪声，不能只凭单帧判断是否在运动。

## 5. 四路 BRAKE 通信频率测试

此测试只发送 BRAKE，不产生 FOC 运动指令。先停止终端 2 的反馈节点，保留 `roscore`，再执行：

```bash
cd ~/Desktop/try_legged_control
sudo bash -c 'source /opt/ros/noetic/setup.bash && \
source /home/eiydh/Desktop/try_legged_control/devel/setup.bash && \
exec rosrun colt_motor_hw colt_brake_runtime'
```

节点每五秒打印各电机的累计平均有效反馈频率。此前约 30 秒测试中，12 个电机均约 525～526 Hz；累计平均频率不代表每个周期都准时，也不能代替 FOC 带载测试。结束时按 `Ctrl+C`。它与反馈节点及单电机测试程序不能同时占用串口。

## 6. 准备 MPC 模型

当前 `task.info` 默认重新编译 CppAD 模型。可在启动电机驱动前完成模型准备，避免模型编译与电机通信同时占用计算资源。下面的程序不访问电机或 IMU：

```bash
cd ~/Desktop/try_legged_control
source /opt/ros/noetic/setup.bash
source devel/setup.bash
python3 -B src/motor_control/prepare_colt_models.py | tee /tmp/colt-preparation.log
```

等待输出 `Model preparation complete` 和 `Prepared task file: /tmp/colt_mpc_models_.../task.info`。记下输出的完整 task 文件路径，下一节启动时要用到。生成目录位于 `/tmp`，重启后可能被清除。模型、URDF 或相关配置更改后重新准备模型。

## 7. 启动实机站立待机

停止第 4、5 节中所有占用电机串口的程序。机器人保持稳定承托，独立断电急停可用。在第 6 节模型准备完成后运行：

```bash
cd ~/Desktop/try_legged_control
TASK_FILE=$(sed -n 's/^Prepared task file: //p' /tmp/colt-preparation.log | tail -n 1)
test -f "$TASK_FILE" && sudo bash -c 'source /opt/ros/noetic/setup.bash && source devel/setup.bash && exec roslaunch colt_motor_hw gm8010_mpc.launch task_file:="$1"' _ "$TASK_FILE"
```

这个终端保持运行。启动时四路总线发送 BRAKE 并读取反馈；等待 `Received fresh BRAKE feedback from all 12 motors` 和 `GM8010 standby ready: legged controller loaded, awaiting manual start.`。后者表示控制器已加载，尚在等待启动。

另开终端，加载 ROS 环境并检查：

```bash
source /opt/ros/noetic/setup.bash
source ~/Desktop/try_legged_control/devel/setup.bash
rosservice call /controller_manager/list_controllers
rostopic echo -n 1 /joint_states
rostopic echo -n 1 /h30/imu
```

关节状态控制器应为 `running`，`controllers/legged_controller` 应为 `initialized` 或 `stopped`。确认 12 个关节读数和 H30 姿态与当前状态对应。启动终端每五秒报告 `control_hz`、最慢电机有效反馈频率、最大控制间隔和电机回包时间差，持续观察是否出现反馈错误或超时。

## 8. 起立并进入 MPC 站立

**以下启动命令会立即向 12 个电机发送 FOC 指令，机器人开始起立。**保持承托和急停可用，在已加载 ROS 环境的另一个终端执行：

```bash
rosservice call /controller_manager/switch_controller \
  "{start_controllers: ['controllers/legged_controller'], stop_controllers: [], strictness: 2, start_asap: true, timeout: 5.0}"
```

当前配置在 5 秒内从启动关节角插值到站姿目标，起立阶段使用 `kp=40`、`kd=1.5`。控制器要求最大关节角误差小于 0.15 rad、估计机身高度大于 0.24 m、姿态角在设定范围内，并持续稳定 0.5 秒，随后请求第一份 MPC 策略。启动终端输出 `Stand-up posture settled; handing over to MPC + WBC.` 表示开始交接。

```bash
rostopic echo -n 1 /legged_robot_mpc_ready
```

`data: True` 表示已取得符合时间要求的 MPC 策略。若收到 `False`，等待起立和策略计算完成后再次查看。`switch_controller` 返回成功只表示控制器切换请求被接受，起立和 MPC 策略仍需根据日志及该话题确认。

**起立超过 10 秒仍未满足稳定条件时，控制器会停止并清零关节指令，机器人会失去主动支撑力矩。**发生异常或需要停止时，先由承托装置承受机身重量，再处理控制器停止或电机断电。反馈、指令超时或通信错误也可能终止驱动，日志中的最终 BRAKE 应答用于检查各电机是否确认收到命令。

当前电机反馈和控制指令的超时阈值为 30 ms，H30 IMU 超时阈值为 20 ms。发生 `Hybrid arm rejected` 时，记录后续的闭锁原因、指令年龄和最旧反馈年龄，用于排查控制循环或通信延迟。

若控制器输出 `External IMU rejected`，请保存整行日志。其中 `reason` 区分 `stale_receipt`（控制器收到 IMU 回调距今超时）、`stale_stamp`（消息时间戳过旧）、`future_stamp`、`wrong_frame`、四元数或数据无效等情况；`receipt_age_ms`、`stamp_age_ms`、`timeout_ms` 和 `control_period_ms` 分别表示回调年龄、消息时间戳年龄、阈值和本次控制周期。数值 `-1000` 表示缺少可计算的时间，不是实际年龄。结合相邻的 `control_hz`、`max_control_gap_ms` 和 MPC 耗时一起记录。诊断不改变 20 ms 判定或失败后的停止行为；异常后先承托机身。

真机默认关闭控制器内的 MPC 轨迹和自碰撞可视化，减少控制周期中的非必要计算；MPC 观测、速度和步态接口仍保留。需要可视化时，可向第 7 节的 `roslaunch` 命令附加 `visualization:=true`，并重新评估时序。如果发生电机看门狗故障，保存整行 `GM8010 control loop stopped`：`latched_reason=watchdog` 后的 `command_age_ms`、`oldest_feedback_index` 和 `feedback_age_ms` 是工作线程记录的触发时数据；`current_snapshot` 是报告时的较晚快照。`no_worker_fault_latched` 表示主循环发现异常时没有可用的工作线程闭锁记录。`control_period_ms`、`previous_manager_update_ms`、`window_max_control_gap_ms` 和 `window_max_rx_skew_ms` 用于分析当时控制与通信时序。看门狗阈值和停机行为未改变。

真机启动默认设置 `mpc_thread_priority:=0`：MPC 与 SQP 工作线程继承创建线程的调度策略，不再主动请求 task 文件中的 FIFO 50 优先级，避免其优先于普通调度的控制及串口线程。需要恢复 task 文件中的优先级时可使用 `mpc_thread_priority:=-1`。这项设置不保证实时性；应记录带载时的控制周期、反馈年龄和 MPC 计算耗时，并确认策略能按时更新。

参考 Dog-control 的周期统计方式，驱动每 5 秒还输出 `control_p95_ms_upper`、`control_p99_ms_upper` 和 `manager_p99_ms_upper`；它们是 0.1 ms 分桶的百分位上界，100 ms 以上计入 `timing_overflow_count`。这些统计值不能替代最大值或完整的带载验收。真机默认将 `/legged_robot_mpc_observation` 发布上限设为 100 Hz（可通过 `observation_publish_rate` 修改，0 表示每次更新都发布）；控制器、状态估计、WBC 和电机通信的更新频率不因该设置改变。每次启动应确认实际时序，不能将这些修改视为真机故障已排除。

## 9. 站立后执行 trot

完成第 8 节，确认机器人站稳、`/legged_robot_mpc_ready` 为 `True`，并保持启动实机控制的终端运行。另开控制终端：

```bash
cd ~/Desktop/try_legged_control
source /opt/ros/noetic/setup.bash
source devel/setup.bash
```

先确认承托装置、独立断电急停、平整地面和活动空间可用。trot 尚未在真机动态验证；不要同时运行其他 `/cmd_vel` 或步态命令发布程序。先以零速度原地踏步：

```bash
rosrun colt trot_forward.py --speed 0 --duration 3
```

脚本会等待稳定站立，请求 trot，并保持零速度直到观测到两组对角相位；然后原地踏步 3 秒，最后请求四足 stance 并等待站稳。`--duration` 不包括切换、加减速和等待站稳的时间。正常结束会输出 `Returned to stance`。执行期间按 `Ctrl+C` 会请求减速并返回 stance；通信或控制故障时不能保证这一过程完成。

实机使用 MPC 策略中的固定相位作为状态估计和 WBC 的接触状态，不读取足端接触传感器。LF/RH（观测模式 9）与 RF/LH（模式 6）各支撑 0.5 秒，周期 1.0 秒；站立模式为 15。可以在另一终端查看：

```bash
rostopic echo /legged_robot_mpc_observation/mode
```

这里的模式是计划接触状态，不能证明足端实际踩实，也不会因提前落地、悬空或打滑自动改变。先确认原地踏步可靠，再逐步尝试低速前进，例如：

```bash
rosrun colt trot_forward.py --speed 0.03 --duration 3
```

速度单位是 m/s；脚本默认使用 2 秒加减速，允许的速度范围为 0～0.15 m/s。里程来自状态估计，需要结合现场观察。

也可使用原生接口手动切换步态；不要与上述脚本同时使用。站稳后执行：

```bash
rosservice call /colt_gait/set_trot "data: true"
```

服务成功只表示请求已排队，步态在当前 MPC 预测区间之后生效。需要返回站立时，停止速度命令并等待机器人减速，再执行：

```bash
rosservice call /colt_gait/set_trot "data: false"
```

速度命令超时 0.5 秒会请求零速度，但不会自动退出 trot；必须请求 stance，并观察模式回到 15、机器人稳定。

## 10. 站立后趴下

先停止所有速度命令，并确认机器人已返回模式 15、站稳至少 1 秒。若上一节脚本已正常结束，可以直接请求趴下；若使用手动步态命令，先调用 `set_trot false` 并等待生效。然后执行：

```bash
rosservice call /controllers/legged_controller/stand_down "{}"
rostopic echo /controllers/legged_controller/stand_down_complete
```

服务返回成功表示请求已排队，控制周期还会再次检查站立是否稳定；条件不满足时请求会被拒绝或丢弃。完成话题初始为 `data: false`；当关节到达目标附近并停稳后变为 `data: true`。若未达到目标，控制器继续保持目标并输出告警。

趴下目标取自**本次控制器起立前记录的关节角**，因此启动控制器时机器人应处于期望的趴姿。目标会在 URDF 关节限位内保留 0.05 rad 余量，未必与原始趴姿完全相同。默认使用 8 秒插值，并从 MPC/WBC 过渡到关节 PD；完成后控制器继续保持目标姿态，不自动停止或断电。确认趴下后若需停止控制，按第 11 节操作。

趴下动作尚未经过实机验证；应先确保承托和独立断电急停可用，再进行测试。计划接触和关节到位状态均不能证明机身已经接触地面。

## 11. 停止控制

先让承托装置支撑机身，然后在控制终端执行：

```bash
rosservice call /controller_manager/switch_controller \
  "{start_controllers: [], stop_controllers: ['controllers/legged_controller'], strictness: 2, start_asap: true, timeout: 5.0}"
```

停止控制器会撤销主动支撑力矩。确认机器人已由承托装置支撑后，可在启动 `roslaunch` 的终端按 `Ctrl+C` 结束驱动。

## BRAKE 状态高速反馈诊断

每次上电后先确认相同参考姿态并重新采集及配对零点。停止其他占用四路串口的节点，保持独立 `roscore`，机器人静止，然后启动：

```bash
sudo bash -c 'source /opt/ros/noetic/setup.bash && \
source /home/eiydh/Desktop/try_legged_control/devel/setup.bash && \
exec roslaunch colt_motor_hw feedback_and_imu.launch \
  enable_preview:=true confirm_reference_pair:=true \
  motor_publish_rate_hz:=550 enable_timing_diagnostics:=true'
```

另一个已 `source /opt/ros/noetic/setup.bash` 及工作区 `devel/setup.bash` 的终端运行：

```bash
python3 -B src/motor_control/record_feedback_timing.py \
  --windows 4 --timeout 40 \
  --csv /tmp/colt_feedback_timing_$(date +%Y%m%d_%H%M%S).csv
```

550 是 ROS 发布目标，不是每台电机 550 次新反馈；`received_hz` 是主机收到有效反馈率，`new_at_publish_hz` 是快照中该电机序列已更新的频率。`all_12_new_hz` 是全部电机相对上一次快照均更新的频率。`duplicate_publishes` 是当前快照重复引用上次的同一电机反馈，`skipped_samples` 是采样发生后被较新反馈覆盖、没出现在快照的数目，不等于串口丢包。`preview_received_hz` 是这个诊断订阅器观测到的关节预览频率，不证明控制器获得同等数量新样本。最大年龄和跨电机时间差基于主机接收时刻，不能证明硬件同步。该统计用于检查反馈时序，实际带载频率以现场记录为准。
