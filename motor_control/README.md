# 四路 RS-485 宇树电机控制（不使用 ROS）

适用于宇树官方型号 **GO-M8010-6**。直接在 Linux 电脑上运行，不需要 `roscore`、catkin、Gazebo 或 Python 电机绑定。

提供四路并行通信、12 个电机反馈、停止、阻尼、单关节相对位置、速度和力矩控制。位置、速度、力矩运动先限制为单关节，便于确认实际安装方向和行程。这个程序不执行四足起立或步态。

## 官方依据与 SDK

- [宇树型号参数](https://www.unitree.com/go1/motor/)：GO-M8010-6、RS-485、4 Mbps、减速比 6.33。
- [宇树电机文档入口](https://support.unitree.com/home/zh/Motor_SDK_Dev_Guide)。该网页通过脚本加载，具体程序接口以以下官方 SDK 文件核对。
- [官方 actuator SDK](https://github.com/unitreerobotics/unitree_actuator_sdk/tree/5b79a42d81cd69adac1367db79efdb972a898fd1)：固定提交 `5b79a42d81cd69adac1367db79efdb972a898fd1`。
- [SDK 单位换算说明](https://github.com/unitreerobotics/unitree_actuator_sdk/blob/5b79a42d81cd69adac1367db79efdb972a898fd1/README.md)、[GO 示例](https://github.com/unitreerobotics/unitree_actuator_sdk/blob/5b79a42d81cd69adac1367db79efdb972a898fd1/example/example_goM8010_6_motor.cpp)、[帧和模式定义](https://github.com/unitreerobotics/unitree_actuator_sdk/blob/5b79a42d81cd69adac1367db79efdb972a898fd1/include/unitreeMotor/include/motor_msg_GO-M8010-6.h)。

`third_party/unitree_actuator_sdk/` 随附未修改的官方头文件、x86_64/ARM64 动态库和许可证；来源与 SHA-256 见 [SOURCE.md](third_party/unitree_actuator_sdk/SOURCE.md)。编译不联网下载依赖。仓库原有的 `unitree_legged_sdk` 是机器人 UDP SDK，不能替代这里的电机 SDK。

程序调用官方 `MotorCmd::modify_data()` 和 `MotorData::extract_data()`，由 SDK 完成协议封装、CRC 和反馈解码。串口收发使用 Linux `termios`/`poll`：官方 `SerialPort` 二进制依赖的部分旧式串口 ioctl 不适用于模拟串口和部分 USB 转换器，因此这里增加普通 USB 串口适配层，没有修改或重写官方电机协议实现。

## 接线和映射

USB 转四路 485 必须支持**每路 4,000,000 baud、8N1、半双工自动收发切换**；不支持该速率的转换器不能靠降低波特率使用本程序。手动 RTS/GPIO 方向控制的适配器尚未实现。系统接受波特率设置也不代表转换器的实际电气时序已经验收。

每个 485 通道接对应腿的三个电机，共用该通道的 A/B；电机由独立电源供电，按官方要求核对供电、极性及信号参考地。USB 转换器不为电机提供驱动电源。首次调试固定机身、让待测关节可自由小幅运动，并先测单个关节。

| 串口 | 腿 | HAA ID | HFE ID | KFE ID |
|---|---|---:|---:|---:|
| `/dev/ttyUSB0` | LF 左前 | 2 | 0 | 1 |
| `/dev/ttyUSB1` | LH 左后 | 5 | 3 | 4 |
| `/dev/ttyUSB2` | RF 右前 | 8 | 6 | 7 |
| `/dev/ttyUSB3` | RH 右后 | 11 | 9 | 10 |

配置文件：[config/motors.csv](config/motors.csv)，格式为 `关节名,串口,ID,方向`。方向目前全部为 `+1`，表示使用电机自身正向；尚未标定为 URDF 的关节正向。需要反转某关节的应用坐标时将其设为 `-1`。程序不修改电机 ID、固件或内部零点。

final_rc 的四个 KFE 已增加反向 2:1 外置齿轮，使用单独的 [config/final_rc_motors.csv](config/final_rc_motors.csv)：格式为 `关节名,串口,ID,方向,外置减速比幅值`，KFE 为 `-1,2`，其他关节为 `+1,1`。旧四列文件仍按外置减速比 1 读取。选择新映射后，输出角度、速度、力矩和增益均以外置齿轮之后的关节侧为准；编码器到 URDF 的零位仍需另行标定。

```bash
motor_control/build/motorctl map --config motor_control/config/final_rc_motors.csv
```

所有 final_rc 调试命令都应显式加上该 `--config`；旧配置和历史测试文件保持原约定。`map` 只显示地址、方向及内外总减速比，不连接电机。

USB 插拔后 `/dev/ttyUSB*` 编号可能变化。用 `ls -l /dev/serial/by-id/ /dev/serial/by-path/` 确认物理通道，可将配置改为相应的稳定路径；也可用 `--config /绝对路径/motors.csv` 选择其他映射。

## 编译与离线检查

```bash
cd /home/ydh/Desktop/try_legged_control
cmake -S motor_control -B motor_control/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build motor_control/build -j2
motor_control/build/motorctl map
motor_control/build/motorctl --help
```

构建要求 Linux x86_64/ARM64、C++17 编译器、CMake ≥3.10；测试使用 Python 3 标准库。没有 ROS 链接依赖。

命令默认仅预览，**不打开串口、不发送数据**：

```bash
motor_control/build/motorctl move --joint LF_HAA --delta 0.05 --duration 3
```

加 `--execute` 才实际执行。默认编入的配置路径指向本工作空间；移动整个目录后重新编译，或显式使用 `--config`。

## 实际运行

以下命令均在工作空间根目录执行。退出之前占用串口的上位机、SDK 示例或控制程序，不要同时运行多个控制进程。

### 1. 权限

当前设备权限为 `root:dialout`、`660`，运行用户需要相应的读写权限：

```bash
id
ls -l /dev/ttyUSB{0,1,2,3}
```

若用户尚无权限，可在主机终端临时授权（只给当前用户，不给所有用户开放串口）：

```bash
sudo setfacl -m u:$(id -un):rw /dev/ttyUSB{0,1,2,3}
```

结束后可用 `sudo setfacl -x u:$(id -un) /dev/ttyUSB{0,1,2,3}` 撤销该条授权；设备重新插拔后需重新检查权限。无需以 root 运行整个控制程序。

### 2. 先检查左前 HAA（ID 2）

```bash
motor_control/build/motorctl status --joint LF_HAA --duration 2 --execute
```

输出 `q_out`（rad）、`dq_out`（rad/s）、`tau_out`（N·m）、温度和错误码。

**`status` 不是被动读取**：电机按请求返回反馈，所以程序发送官方 `BRAKE`（模式 0，协议称“锁定”）和全零控制字段，会改变电机当前控制模式。不要在其他控制器运行时使用。

确认单关节通信后，再检查左前腿或全部电机：

```bash
motor_control/build/motorctl status --leg LF --duration 2 --execute
motor_control/build/motorctl status --all --duration 2 --execute
```

### 3. 小幅相对位置控制

```bash
motor_control/build/motorctl move --joint LF_HAA --delta 0.05 --duration 3 --hold 1 --kp 5 --kd 0.2 --execute
```

读取该电机初始角度，以三次平滑轨迹在 3 秒内向正方向运动 **0.05 rad（约 2.86°，输出侧）**，保持 1 秒，然后发送模式 0。`--delta -0.05` 是从**下一次运行的实际初始角度**再移动 -0.05 rad，并非恢复软件保存的某个绝对零点。

如需短时保持当前角度，使用 `move --joint LF_HAA --delta 0 --duration 3 --hold 0 --execute`。

### 4. 阻尼、速度、力矩

```bash
# 单关节阻尼；也支持 --leg LF 或 --all
motor_control/build/motorctl damping --joint LF_HAA --kd 0.2 --duration 3 --execute

# 输出侧 0.1 rad/s，2 秒总时长，起止各 0.5 秒平滑加减速
motor_control/build/motorctl velocity --joint LF_HAA --speed 0.1 --kd 0.2 --duration 2 --ramp 0.5 --execute

# 输出侧 0.2 N·m 纯前馈力矩，起止各 0.5 秒平滑加载/卸载
motor_control/build/motorctl torque --joint LF_HAA --torque 0.2 --duration 2 --ramp 0.5 --execute
```

`velocity` 用 SDK 的速度反馈项，实际速度受负载和阻尼增益影响；`torque` 将 `kp`、`kd` 都设为零。运动结束和 Ctrl+C 均尝试向本进程选中的电机发送模式 0。

单独发送停止命令：

```bash
motor_control/build/motorctl stop --all --execute
```

程序独占已打开的串口。若另一个 `motorctl` 仍在运行，先在那个终端按 Ctrl+C；第二个进程不会抢占串口发送停止命令。

## 单位、执行与限制

设总减速比幅值 `r = queryGearRatio(GO_M8010_6) × external_reduction`、配置方向 `s=±1`。
新 final_rc 配置下 KFE 的 `r=6.33×2=12.66、s=−1`，HAA/HFE 的 `r=6.33、s=+1`：

```text
SDK q   = s × q_out × r
SDK dq  = s × dq_out × r
SDK tau = s × tau_out / r
SDK kp  = kp_out / r²
SDK kd  = kd_out / r²

q_out   = s × feedback.q / r
dq_out  = s × feedback.dq / r
tau_out = s × feedback.tau × r
```

这是理想减速比换算，输出侧位置仍是编码器坐标，未包含机械安装零位标定。没有使用 A1/B1 专用的额外增益常数。
KFE 的关节侧 40 N·m 对应电机内置减速器输出轴 −20 N·m、SDK 转子指令约 −3.15956 N·m。
新映射允许 KFE 的 `--torque-limit` 最大 40 N·m；HAA/HFE 仍最大 20 N·m。旧映射的 KFE 因外置比为 1，仍最大 20 N·m。默认调试阈值保持 2 N·m。

- 同一个串口只有一个线程，依次寻址三个电机；四路并行。默认请求每电机 100 Hz，实际周期受 USB 延迟和反馈时间影响；退出时打印实际循环频率和超周期次数，不承诺硬实时或四路严格同步。
- 每条选中总线的工作线程默认绑定到当前进程允许使用的不同物理核心；启动时 `CPU_BIND` 显示串口和逻辑 CPU 编号。也可用 `--cpus 0,1,2,3` 手动指定，顺序按选中的串口路径排序；数量必须等于选中的总线数，CPU 必须在当前进程的可用集合中。单腿只需要一个编号。手动指定时，需自行确认这些编号不属于同一物理核的超线程。绑核不隔离其他进程或中断，也不保证硬实时。
- `--no-affinity` 让工作线程继承进程的 CPU 可用集合，不主动绑核；与 `--cpus` 不能同时使用。
- 正常控制开始发送之前先打开全部选中串口；预检时向所有选中电机发送模式 0 并检查反馈，全部通过才进入 FOC。未选中的电机不接收命令。单独的 `stop` 命令会继续停止其余可用通道，即使某一路不存在，并以非零退出码报告失败。
- 每次收发总超时 20 ms，使用官方 CRC 检查，并核对反馈 ID、模式及数值。异常时停止所有工作线程，逐个尝试向选中的电机发送模式 0；某个电机未应答不会跳过其他电机的停止尝试。
- 活动控制检查电机错误码、温度 ≥60°C、输出速度绝对值 >2 rad/s、相对初始位移和反馈力矩。默认位移阈值 0.5 rad，默认力矩阈值 2 N·m，可用 `--max-travel`、`--torque-limit` 设置。检测发生在收到反馈以后。
- 默认调试范围：相对位置 ±0.25 rad，目标速度 ±0.5 rad/s，`kp≤20`、`kd≤2`；运动时长最多 60 秒。位置轨迹峰值速度也检查不超过 0.5 rad/s。
- **`--torque-limit` 限制前馈请求并检查反馈，不是电机端的总力矩硬限幅。** 位置/速度模式在电机内部叠加反馈力矩，本程序不能保证总输出被硬限制在该值；Gazebo 中 HAA/HFE 20、KFE 40 N·m 的执行端保护不适用于此独立硬件通路。
- 发送模式 0不等于机械急停或保证维持姿态。USB 断开、掉电、进程被 `SIGKILL`、主机故障时无法保证停止命令送达；本程序没有配置或假定电机固件具备通信断流看门狗。

## 离线验证

### 零力矩通信频率测试

`bench` 使用 FOC 模式，`q=dq=tau=kp=kd=0`；四路配置仍可使用，但只有实际连接并上电的通道才能选择执行。不同于 `status` 的模式 0，这里用无刚度、无阻尼、无前馈力矩的 FOC 帧测试。

本次 ID 8、6、7 接到 USB0 时，使用单独配置文件：

```text
RF_HAA,/dev/ttyUSB0,8,1
RF_HFE,/dev/ttyUSB0,6,1
RF_KFE,/dev/ttyUSB0,7,1
```

例如该文件保存为 `/tmp/usb0_motors.csv` 后：

```bash
# 每个电机请求 100 Hz；实际速率以统计输出为准
motor_control/build/motorctl bench --config /tmp/usb0_motors.csv --leg RF --duration 10 --hz 100 --execute

# 不主动限速，测量当前主机、转换器及三电机轮询的吞吐量
motor_control/build/motorctl bench --config /tmp/usb0_motors.csv --leg RF --duration 10 --hz 0 --execute
```

可加 `--report /路径/新文件.csv` 保存报告，已有文件不覆盖。统计窗口排除启动探测和结束停止请求；逐电机输出尝试数、成功数、错误数、成功应答数/测量秒数、收发往返延迟的均值/P95/P99/最大值、最大反馈间隔，以及最终停止是否应答。不会在测速循环中持续打印反馈以影响频率。`--hz 0` 仅允许 `bench` 使用；同一串口仍逐电机请求并等待反馈，不发送广播。

指令为零不代表测得的反馈力矩必定严格为零；程序报告反馈力矩绝对值峰值。通信超时或反馈校验失败时中止本轮并尝试停止，不将失败样本计为成功应答。FTDI `latency_timer` 等主机参数会影响结果，测速本身不修改这些参数。

### 自动化测试

```bash
cd /home/ydh/Desktop/try_legged_control/motor_control/build
ctest --output-on-failure
```

测试完全不接触 `/dev/ttyUSB*`：

- C++ 测试核对 12 个映射、方向和减速比换算、参数拒绝、轨迹、真实官方 SDK 的帧封装与反馈解码、独立 CRC 检查。
- Python 创建四个模拟串口，运行真实 `motorctl` 和 SDK，覆盖全部 ID、相对位置、速度、力矩、Ctrl+C，以及超时、CRC、帧头、ID、电机错误、温度、位移异常后的停止；检查退出时恢复原串口参数。

当前开发环境未提供这四个真实 USB 设备，以上属于离线验证；实际转换器的 4 Mbps 能力、电机应答、安装方向及机械负载仍需按前述单关节步骤验证。
