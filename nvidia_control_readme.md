# Jetson 实机控制流程

本文记录 Jetson Orin Nano Super 8 GB、Ubuntu 20.04 和 ROS Noetic 环境下的 GM8010 实机站立流程，包括电机参考值采集、模型准备、BRAKE 待机、起立和 MPC 接管。用户报告实机已经能够站立。运行频率和带载稳定性以本次现场日志为准。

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

该程序会向电机发送 BRAKE 并逐个读取，每个电机采样五次；全部成功后更新 `src/motor_control/calibration/zeros.json`，原文件另存。若采集失败，应检查输出，不要使用失败后的结果。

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
python3 -B src/motor_control/prepare_colt_models.py
```

等待输出 `Model preparation complete` 和 `Prepared task file: /tmp/colt_mpc_models_.../task.info`。记下输出的完整 task 文件路径，下一节启动时要用到。生成目录位于 `/tmp`，重启后可能被清除。模型、URDF 或相关配置更改后重新准备模型。

## 7. 启动实机站立待机

停止第 4、5 节中所有占用电机串口的程序。机器人保持稳定承托，独立断电急停可用。以第 6 节输出的实际路径替换下面的 `/tmp/填写输出目录/task.info`：

```bash
cd ~/Desktop/try_legged_control
TASK_FILE=/tmp/填写输出目录/task.info
sudo bash -c 'source /opt/ros/noetic/setup.bash && source devel/setup.bash && exec roslaunch colt_motor_hw gm8010_mpc.launch task_file:="$1"' _ "$TASK_FILE"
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

`data: True` 表示已取得符合时间要求的 MPC 策略。`switch_controller` 返回成功只表示控制器切换请求被接受，起立和 MPC 策略仍需根据日志及该话题确认。

**起立超过 10 秒仍未满足稳定条件时，控制器会停止并清零关节指令，机器人会失去主动支撑力矩。**发生异常或需要停止时，先由承托装置承受机身重量，再处理控制器停止或电机断电。反馈、指令超时或通信错误也可能终止驱动，日志中的最终 BRAKE 应答用于检查各电机是否确认收到命令。

## 9. 停止控制

先让承托装置支撑机身，然后在控制终端执行：

```bash
rosservice call /controller_manager/switch_controller \
  "{start_controllers: [], stop_controllers: ['controllers/legged_controller'], strictness: 2, start_asap: true, timeout: 5.0}"
```

停止控制器会撤销主动支撑力矩。确认机器人已由承托装置支撑后，可在启动 `roslaunch` 的终端按 `Ctrl+C` 结束驱动。

## 历史测试记录

目标为相对启动位置逆时针 5°，最终 `final_ccw_deg=3.22648`，`brake_ack=111111111111`。节点报告目标误差超过 1°；这次运动没有达到目标。日志中反馈角一度约 3.46°、后来约 3.21°；单凭这些反馈无法判定反向变化或未到位的原因。反馈力矩是通过减速比换算的估算值，不能当作独立测量的输出轴力矩。

2026-12-04 动态记录 `/tmp/colt_lf_motion_20261204_142418.csv`：1076 帧、覆盖 11.91 秒，LF_HAA 相对位置从 0° 增至约 0.62°，未达到 2° 目标；速度反馈均值约 -0.02035 rad/s，同一段由位置计算的平均斜率约 +0.00090 rad/s。此前静态采样的 LF_HAA 速度反馈均值约 -0.01965 rad/s，表明反馈偏置可能掩盖这次很慢的运动；这不能单独证明动态速度的准确性或偏置来源。测试 ROS 日志报告 `brake_ack=111111111111`，即 12 个电机均应答 BRAKE。不要直接重试或将静态偏置应用于实时控制。

同日 `--target-deg 1 --duration-s 3` 的第二份记录 `/tmp/colt_lf_motion_20261204_143938.csv` 覆盖 4.93 秒、446 帧，最终位置约 0.1475°，未达到 1° 目标，`brake_ack=111111111111`。静态数据初始化的离线观测器在该次运动段给出平均约 +0.000555 rad/s，位置中心斜率约 +0.000569 rad/s；两者共享相同位置数据，不能将一致性视为独立准确度或时延验证。

同日增加 `--ff-nm 0.3` 的 1°/3 秒记录 `/tmp/colt_lf_motion_20261204_151151.csv` 最终反馈约 0.2117°，`brake_ack=111111111111`，未达到目标。目标达到 1°、反馈约 0.205° 的一次日志中，前馈请求 0.3 N·m、总力矩请求估算约 0.871 N·m，低于 2 N·m 软件上限；反馈力矩换算值约 0.791 N·m，不是独立测量的输出轴力矩。默认每次使用当前位置作相对起点，几次测试起始姿态可能不同，不能仅凭结果差异归因。该程序在 Jetson 上计算关节侧 PD 加前馈，再根据方向与减速比转换为转子侧力矩请求，SDK 命令的 `kp`、`kd` 为零；到固定时长后尝试 BRAKE，并非持续等待到位。

同日 `Kp=400、Kd=1、--ff-nm 0.3` 的 1°/3 秒记录 `/tmp/colt_lf_motion_20261204_154718.csv` 覆盖 2.55 秒，节点在反馈速度 `0.411001 rad/s` 超过 `0.35 rad/s` 阈值时停止，报告 `final_ccw_deg=0.897303`、`brake_ack=111111111111`。记录器以约 100 Hz 发布采样，未必记录到 500 Hz 循环中的同一速度尖峰；不能根据本次数据确定其是真实速度还是反馈异常。该次不是到位正常结束，也没有继续运行到目标。发生速度超限后不得直接提高阈值或盲目重复；需结合机构状况与更高频反馈检查。

随后确认当前位置逆时针 5° 空间后，以 `Kp=300、Kd=1、--ff-nm 0.3 --target-deg 5 --duration-s 10` 测试，日志报告 `final_ccw_deg=4.8701`、`brake_ack=111111111111`，所收集日志未显示速度超限；记录器 `/tmp/colt_lf_motion_20261204_160535.csv` 覆盖约 11.97 秒、1084 帧。该次仅代表 LF_HAA 单次试验，2 N·m 为软件请求上限，不能证明真实力矩已标定或全身可运行 MPC。使用同一静态片段初始化的离线速度观测器输出均值约 +0.007388 rad/s，同源编码器位置中心斜率约 +0.007381 rad/s；后者不是独立真值，不能据此确定动态精度或时延。

2026-12-04 静止 BRAKE 原始帧测试：12 个电机的速度字段均值均为负，SDK 转子速度均值约 -0.097 至 -0.177 rad/s，每个电机 498～499 帧，SDK 与按协议字段直接计算的结果最大相差约 0.000002 rad/s；同期转子位置波动范围约 0.000383～0.000767 rad。该结果说明非零速度已存在于本程序解释的原始帧字段，不能据此断定硬件、固件或其他环节的根因。

2026-12-04 静止影子记录（`/tmp/colt_estimator_update_20261204_232517.csv`）：79 个消息覆盖约 7.903 秒、3948 次更新；世界系竖直加速度均值约 −0.009367 m/s²，IMU 预测和全部测量修正对竖直速度的平均变化率分别约 −0.009367 和 +0.008659 m/s²，合计记录区间变化约 −0.00560 m/s。四个软件接触标志均为 false，外部里程计更新为零。此结果不是足端受力或加速度计偏置的独立测量，不应直接转化为运动时补偿。

本次同步的静止传感器、影子里程计和估计器更新数据已备份到 `src/motor_control/diagnostic_data/20261204_stationary/`。

## 无足端传感器时的计划接触状态

实机控制器使用 MPC 策略中的计划相位作为状态估计和 WBC 的接触状态。`legged_controllers/config/colt/gait.info` 配置 0.6 秒 trot，LF/RH 与 RF/LH 每 0.3 秒交替为计划支撑。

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

550 是 ROS 发布目标，不是每台电机 550 次新反馈；`received_hz` 是主机收到有效反馈率，`new_at_publish_hz` 是快照中该电机序列已更新的频率。`all_12_new_hz` 是全部电机相对上一次快照均更新的频率。`duplicate_publishes` 是当前快照重复引用上次的同一电机反馈，`skipped_samples` 是采样发生后被较新反馈覆盖、没出现在快照的数目，不等于串口丢包。`preview_received_hz` 是这个诊断订阅器观测到的关节预览频率，不证明控制器获得同等数量新样本。最大年龄和跨电机时间差基于主机接收时刻，不能证明硬件同步。无实机测量结果前不可声称完成 500 Hz，速度观测器仍为 50 Hz 的候选实现。
