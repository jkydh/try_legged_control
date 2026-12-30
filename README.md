# final_rc / legged_control

SolidWorks 四足模型接入 ROS Noetic、Gazebo、OCS2 SQP MPC 和 Weighted WBC。
当前默认流程：**打开 Gazebo → 无动力自然趴下 → 手动启动控制器 → 平滑起立 → MPC + WBC 保持站立**。
站稳后可以执行下文的 **trot 前进**或实验版 **bound 前进**，默认不会自动开始行走。

起立入口使用 legged_control 原有的 `/controller_manager/switch_controller` 服务。
原项目没有独立的趴姿恢复指令，因此本项目在 final_rc 控制器启动阶段新增关节 PD 起立过渡；起立完成后才交接 MPC + WBC。
这不是 MPC 直接从任意倒地姿态恢复，也不支持侧翻、倒扣后的自动翻身。

## 代码入口

| 路径 | 内容 |
|---|---|
| `src/final_rc/` | 当前机器人模型、独立 MPC/WBC 参数、仿真启动、站立/trot 脚本及验收结果 |
| `src/legged_control/` | ROS 控制器、状态估计、MPC 接口、WBC 和 Gazebo 执行限幅 |
| `motor_control/` | 独立串口调试工具、官方电机 SDK、反向 2:1 配置及离线测试 |
| `Imu_test/` | H30 IMU 串口读取与测试；ROS 驱动位于 `legged_hw` |
| `ROBOCON2027.xml` | 已有 MuJoCo 场景资源，引用的 `terrain.png` 尚未随工作目录提供，不属于默认 Gazebo 站立/trot 流程 |
| `problem.md` | 历史问题、模型迁移和调试记录 |

当前运行入口统一使用 `final_rc`；旧 `src/colt` 包已由新模型替换。OCS2、Pinocchio、hpp-fcl 等依赖源码继续随仓库保留。
已有台阶实验接口保留，默认流程不开启；整机验收范围包括平地站立、直线 trot 及实验版低速 bound，详见对应记录。
编译目录与临时日志不纳入版本控制；官方 SDK 的预编译库及许可证属于串口工具的必要依赖，保留在 `motor_control/third_party/`。

## 自测指令流程

使用两个终端：**A 启动 Gazebo，B 发送起立命令与检查**。每个新终端都先加载同一工作空间环境。
无需单独运行 `roscore`，无需设置 `ROBOT_TYPE`，不需要安装软件或执行 sudo。
不要同时启动旧仿真、`display.launch`、其他 controller launch 或速度命令发布节点。

### 1. 终端 A：准备环境、增量编译

```bash
cd /home/ydh/Desktop/try_legged_control
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rospack find final_rc
rospack find legged_controllers
catkin build legged_interface legged_gazebo legged_estimation legged_wbc legged_controllers final_rc --no-deps -j2 -p1
source devel/setup.bash
check_urdf src/final_rc/urdf/final_rc.urdf
```

包路径应指向本工作空间；编译不能有 failed/abandoned；URDF 应成功解析，根 link 为 `base`。
`--no-deps` 使用当前已编译的 OCS2、Pinocchio、hpp-fcl 等依赖，不适用于从未构建依赖的新工作空间。

### 2. 终端 A：打开 Gazebo，等待自然趴下

```bash
roslaunch final_rc mpc.launch cheater:=true
```

没有图形界面时，将上面一条替换为（不要同时运行两条）：

```bash
roslaunch final_rc mpc.launch cheater:=true gui:=false
```

默认 `start_control:=false`，不会自动起立。
启动器先在暂停状态、基座 z=0.28 m 生成折腿模型、设置初始关节并加载控制器；CppAD 编译通常需要几十秒，期间不要手动播放或重置。
加载结束后自动启动关节状态发布、解除物理暂停，机器人关节没有主动控制力矩，会靠重力自然落稳。

等待终端 A 出现：

```text
final_rc ready and unpowered; start controllers/legged_cheater_controller via /controller_manager/switch_controller to stand up
```

再观察几秒，确认机器人已自然趴稳，尚未起立。此时 `final_rc_bringup` 正常退出属于预期，Gazebo 继续运行。

### 3. 终端 B：检查等待起立状态

```bash
cd /home/ydh/Desktop/try_legged_control
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rosservice call /controller_manager/list_controllers
rosservice call /gazebo/get_model_state "{model_name: 'final_rc', relative_entity_name: 'world'}"
rostopic echo -n 1 /joint_states
```

预期：

- `controllers/joint_state_controller` 为 `running`。
- `controllers/legged_cheater_controller` 已加载但尚未启动，通常为 `initialized`（曾停用时也可能为 `stopped`）。
- Gazebo 返回 `success: True`，机身实际高度明显低于 0.2433427 m，机器人处于自然落稳的低姿态。
- 关节主动输出力矩接近 0；此时 MPC 尚未运行，没有 MPC observation 是正常现象。

### 4. 终端 B：使用原生控制器切换命令起立

```bash
rosservice call /controller_manager/switch_controller "start_controllers: ['controllers/legged_cheater_controller']
stop_controllers: []
strictness: 2
start_asap: true
timeout: 5.0"
```

预期返回 `ok: True`。这代表启动请求成功，**不代表起立过程已经完成**。
不需要另发 `/cmd_vel`、不需要重复启动关节状态控制器，也不要启动两个 legged 控制器。
同一轮只需触发一次；若控制器已经 `running`，不要重复发送启动请求。

观察终端 A 的顺序：

```text
Stand-up transition started; MPC/WBC will engage after the posture settles.
Stand-up posture settled; handing over to MPC + WBC.
Waiting for the initial policy ...
Initial policy has been received.
```

机器人先用约 5 秒的平滑关节轨迹从当前姿态展开到站立目标。
达到关节误差、机身高度和倾角要求并持续稳定 0.5 秒后，才启用 MPC + WBC；过渡超过 10 秒仍未就绪会停止并报错。
当前交接条件为：最大关节误差小于 0.15 rad、机身高度大于 0.207 m、俯仰和侧倾均小于 0.25 rad。
`task.info/standup/minimumHeight` 是考虑 PD 重力下沉的交接下限，站立参考高度仍为 0.2433427 m。
起立动作依靠关节力矩，不会通过修改 Gazebo 位姿把机器人抬起来。

### 5. 终端 B：检查站立结果

等出现 `Initial policy has been received`、机器人已站稳后执行：

```bash
rosservice call /controller_manager/list_controllers
rostopic echo -n 1 /legged_robot_mpc_observation
rostopic echo -n 1 /joint_states
rosservice call /gazebo/get_model_state "{model_name: 'final_rc', relative_entity_name: 'world'}"
```

预期关节状态控制器和所选 legged 控制器均为 `running`。
MPC 的 `state.value`、`input.value` 各有 24 项且无 `nan/inf`；`state.value[8]` 是估计基座高度，`[10]`、`[11]` 是俯仰和侧倾角（rad）。
估计高度与 Gazebo 返回的 `pose.position.z` 都应接近 0.2433427 m，稳定四足接触模式通常为 15，HAA/HFE 最终输出力矩不超过 20 N·m，KFE 不超过 40 N·m。

可检查数据连续性，观察几秒后 `Ctrl+C` 结束这条检查：

```bash
rostopic hz /legged_robot_mpc_observation
```

### 6. 终端 B：20 秒站立验收

**起立过渡结束后再执行**。以下命令只读取状态，不创建脚本文件，不发送运动命令。
它采集 20 秒仿真时间（最多等待 120 秒墙上时间），核对稳定高度、姿态、力矩、实际 Gazebo 高度与控制器状态。

```bash
python3 -B - <<'PY_CHECK'
import math
import time
import rospy
from controller_manager_msgs.srv import ListControllers
from gazebo_msgs.srv import GetModelState
from ocs2_msgs.msg import mpc_observation
from sensor_msgs.msg import JointState

rospy.init_node('final_rc_standing_check', anonymous=True)
samples = []
effort = [0.0]
errors = []


def observe(msg):
    state = list(msg.state.value)
    control = list(msg.input.value)
    if len(state) != 24 or len(control) != 24:
        errors.append('MPC state/input dimension is not 24')
        return
    if not all(math.isfinite(v) for v in state + control):
        errors.append('MPC state/input contains NaN or Inf')
        return
    samples.append((msg.time, state[8], state[10], state[11]))


def joint_state(msg):
    if len(msg.name) != 12 or len(msg.effort) != 12:
        errors.append('JointState does not contain 12 joints and efforts')
        return
    if not all(math.isfinite(v) for v in msg.position + msg.velocity + msg.effort):
        errors.append('JointState contains NaN or Inf')
        return
    if any(abs(v) > (40.0 if n.endswith('_KFE') else 20.0) + 1e-9 for n, v in zip(msg.name, msg.effort)):
        errors.append('Per-joint torque limit exceeded: HAA/HFE 20 Nm, KFE 40 Nm')
    effort[0] = max(effort[0], max(abs(v) for v in msg.effort))


rospy.Subscriber('/legged_robot_mpc_observation', mpc_observation, observe, queue_size=1000)
rospy.Subscriber('/joint_states', JointState, joint_state, queue_size=100)
deadline = time.monotonic() + 120.0
while not rospy.is_shutdown() and time.monotonic() < deadline:
    if errors or (samples and samples[-1][0] - samples[0][0] >= 20.0):
        break
    time.sleep(0.1)

try:
    assert not errors, errors[0] if errors else ''
    data = list(samples)
    assert data and data[-1][0] - data[0][0] >= 20.0, 'Insufficient data: 20 simulation seconds required'
    assert all(0.20 < s[1] < 0.35 and max(abs(s[2]), abs(s[3])) < 0.15 for s in data), 'Startup height/attitude out of range'
    steady = [s for s in data if s[0] >= data[-1][0] - 5.0]
    assert all(0.235 < s[1] < 0.26 and max(abs(s[2]), abs(s[3])) < 0.05 for s in steady), 'Standing height/attitude not settled'
    assert 0.0 < effort[0] <= 40.0 + 1e-9, 'No joint effort received, or effort exceeds 40 Nm'
    rospy.wait_for_service('/controller_manager/list_controllers', timeout=5.0)
    controllers = rospy.ServiceProxy('/controller_manager/list_controllers', ListControllers)().controller
    running = {c.name for c in controllers if c.state == 'running'}
    expected = 'controllers/legged_cheater_controller' if rospy.get_param('/final_rc_bringup/cheater') else 'controllers/legged_controller'
    assert expected in running and 'controllers/joint_state_controller' in running, 'Expected controllers are not running'
    rospy.wait_for_service('/gazebo/get_model_state', timeout=5.0)
    actual = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)('final_rc', 'world')
    assert actual.success and 0.235 < actual.pose.position.z < 0.26, 'Gazebo actual body height out of range'
    print('PASS: 20 simulated seconds of standing')
    print('Last 5 s estimated height: %.6f .. %.6f m' % (min(s[1] for s in steady), max(s[1] for s in steady)))
    print('Gazebo actual height: %.6f m' % actual.pose.position.z)
    print('Peak joint effort: %.3f Nm' % effort[0])
except (AssertionError, rospy.ROSException, rospy.ServiceException) as exc:
    print('FAIL:', exc)
    raise SystemExit(1)
PY_CHECK
```

预期出现 `PASS`。该脚本验收的是起立后的保持站立；同时还需通过步骤 2–4 观察“无动力趴下 → 命令起立”的完整过程。
`FAIL` 只退出检查脚本，不会关闭仿真；按下一步暂停并退出，保留终端 A 的报错。

### 7. 结束或异常停止

正常结束：在终端 A 按 `Ctrl+C`，等待 Gazebo 和本轮 ROS 节点退出。
出现剧烈抖动、侧翻、起立超时或 WBC 报错时，可先在终端 B 暂停物理，再到 A 按 `Ctrl+C`：

```bash
rosservice call /gazebo/pause_physics "{}"
```

服务无响应时直接在 A 退出本轮。不要用 Gazebo Reset 复用旧的控制状态；重新测试应完整退出后重启。

### 8. 第二轮：Kalman 估计下手动起立

确认第一轮已完全退出。终端 A：

```bash
roslaunch final_rc mpc.launch cheater:=false
```

无界面时加 `gui:=false`。等待 `final_rc ready and unpowered`，观察自然趴稳。
终端 B 检查 `controllers/legged_controller` 已加载且为 `initialized` 或 `stopped`，然后执行：

```bash
rosservice call /controller_manager/switch_controller "start_controllers: ['controllers/legged_controller']
stop_controllers: []
strictness: 2
start_asap: true
timeout: 5.0"
```

等待起立过渡结束、MPC 初始策略就绪，再重复步骤 5、6，最后按步骤 7 退出。
两轮的唯一控制器选择差别：真值模式用 `legged_cheater_controller`，Kalman 模式用 `legged_controller`。

### 常见现象

| 现象 | 处理 |
|---|---|
| 刚启动时暂停、正在生成 CppAD 库 | 等待加载完成，不手动解除暂停 |
| 已自然趴下但没有起立 | 默认等待手动 `switch_controller` 命令，属于正常状态 |
| 服务返回 `ok: True`，尚未出现 MPC 策略 | 起立过渡仍在进行，先观察动作和阶段日志 |
| `Failed to set threads priority` | 本次不调整系统权限，继续检查实际动作与站立 |
| KDL 根 link 惯量提示 | 可视化链路提示，Pinocchio 仍读取惯量 |
| 包路径错误、找不到包 | 在当前终端重新加载两个 setup，核对 `rospack find` |
| 模型已存在或控制器服务冲突 | 完整退出上一轮，不同时运行两套仿真 |
| 起立超时、`WBC QP failed`、安全检查失败或控制器 stopped | 判为失败，暂停并退出；保留报错，不绕过保护 |
| GUI 无法打开 | 使用 `gui:=false`，通过状态和 Gazebo 服务验收 |
| 120 秒没有收齐 20 秒仿真数据 | 检查 `/clock`、控制器及终端 A；运行正常但较慢时适当增大检查超时 |

以上步骤用于起立和静态站立验收，不发送行走速度；完成后可继续下面的 trot 前进流程。
`start_control:=false` 现在表示“解除暂停、自然趴下、等待手动起立”，不再表示始终暂停。
如需自动触发同一段起立流程，可显式设置 `start_control:=true`；默认仍为手动触发。

## trot 前进

先按上文启动仿真、手动起立，等待 `Initial policy has been received`。
保持终端 A 的 Gazebo 运行，在已加载工作空间环境的终端 B 执行：

```bash
rosrun final_rc trot_forward.py --speed 0.08 --duration 10
```

`--duration` 是匀速段的仿真秒数，`--speed` 单位为 m/s，沿机器人当前朝向前进。
脚本依次完成：

1. 等待 `/legged_robot_mpc_ready` 为真，并连续检测 2 秒稳定四足站立。
2. 调用 `/final_rc_gait/set_trot` 切换 trot，以零速度等待 2 秒，让新步态在当前 MPC 预测区间之后生效。
3. 用默认 2 秒从零加速到 0.08 m/s，再保持 10 秒。
4. 用 2 秒减速到零，再保持零速度 2 秒。
5. 切换回 stance，继续发送零速度 3 秒，检查站立和速度收敛后退出。

正常结束应出现 `Returned to stance` 和估计前进位移。整个过程约 23 秒仿真时间，墙上耗时取决于仿真速度。
此时仍是原来的 legged 控制器在运行，无需重新调用 `switch_controller`。
可再次运行脚本完成下一段前进。

参数示例：

```bash
rosrun final_rc trot_forward.py --speed 0.10 --duration 15 --ramp 10
```

当前脚本限制速度为 `(0, 1.0] m/s`、加减速时间不小于 1 秒；默认等待站稳的墙上超时为 120 秒。1.0 m/s 是参数允许上限，尚未通过对应速度的动态仿真验收。
行走期间在终端 B 按 **Ctrl+C**，脚本会先减速并回到 stance，再退出；不要紧接着关闭终端 A。
如果出现侧翻、控制器停止或求解错误，按前文异常停止步骤暂停物理并退出。
不要同时运行其他 `/cmd_vel` 发布程序、步态命令或导航节点。

### 控制方式与步态参数

行走继续使用状态估计 → SQP MPC → Weighted WBC → 混合关节接口，无需另一个关节轨迹控制器。
起立阶段使用上述 PD 过渡与 final_rc 的名义站姿。

| 项目 | 当前配置 |
|---|---|
| trot 支撑顺序 | LF + RH（模式 9）→ RF + LH（模式 6）循环 |
| 周期 | 0.6 秒，每个对角支撑相位 0.3 秒；无主动腾空相位 |
| 摆腿抬高 | 相对接触位置 0.04 m |
| 地面与足端坐标 | 物理地面 z=0；足端坐标在球心，接触目标高度为 0.019 m |
| 目标机身高度 | 0.2433427 m |
| 速度命令频率 / 超时 | 脚本约 20 Hz；0.5 秒仿真时间无新指令则请求零速度 |
| WBC 关节速度反馈增益 | 1.5（`task.info/wbc/jointVelocityGain`），起立 PD 的 Kd 单独配置 |

步态周期来自 `final_rc/config/gait.info`，服务直接读取该文件，没有在脚本中复制一份周期。
`task.info/swing_trajectory_config/terrainHeight` 表示接触时足端坐标的高度；这里包含 0.019 m 球半径，不是把 Gazebo 地面抬高。
该偏移来自 final_rc 的足端球半径，未配置偏移的其他机器人仍使用原来的零高度。

### 使用原生接口手动控制

也可以在站稳后手动切换步态并持续发送速度；与上面的脚本二选一。

```bash
rosservice call /final_rc_gait/set_trot "data: true"
rostopic pub -r 20 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.08, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

这组原生命令没有脚本的加减速过程。停止 `rostopic pub` 后，速度超时机制会在 0.5 秒后请求零速度。
等待约 2 秒仿真时间，再执行：

```bash
rosservice call /final_rc_gait/set_trot "data: false"
```

步态服务返回成功仅表示模板已发送，约一个 MPC 预测时域后才开始生效。
起立尚未交接 MPC/WBC 时，trot 请求会被拒绝，速度命令也会被忽略。
速度超时只请求零速度，机器人仍可能原地踏步；需要上述 `false` 请求才能回到四足 stance。

### 自动化仿真验收

`src/final_rc/test/trot_integration.py` 会发送控制指令，先验证 20 秒稳定站立，再检查真实 Gazebo 位移、两组对角支撑、四足离地、
状态有限性、姿态、按关节区分的瞬时力矩限制（HAA/HFE 20、KFE 40 N·m）和结束后的站立状态。
同时读取 `/torque_diagnostics`：其峰值在每次执行更新时累计，约 100 Hz 发布，避免仅用 100 Hz 关节状态采样漏检瞬态。
在新启动且已自然趴稳的仿真中，终端 B 执行以下命令；它会代替上文的手动起立命令，并运行一轮前进：

```bash
python3 -B src/final_rc/test/trot_integration.py --start-controller --speed 0.08 --duration 10
```

若已经起立，去掉 `--start-controller`。不要同时运行前进脚本或原生速度命令。
测试末尾应输出 `PASS: trot forward ...`。中断与速度源丢失也可分别验证：

```bash
python3 -B src/final_rc/test/trot_integration.py --speed 0.10 --duration 10 --interrupt-after 9
python3 -B src/final_rc/test/trot_integration.py --speed 0.08 --duration 10 --kill-after 9
```

第二条会强制结束它自己启动的前进脚本，检查速度超时已请求零速度，再主动切回 stance。
更换估计模式时，先完整关闭本轮仿真，再用 `cheater:=false` 重新启动并重复验收。

### 关节侧瞬时力矩保护：HAA/HFE 20，KFE 40 N·m

当前 8 个 HAA/HFE 关节的最终驱动力矩硬限制为 **±20 N·m**，4 个 KFE 为 **±40 N·m**，覆盖起立、行走、步态切换和停车。
该限制针对关节侧最终驱动指令，不包含地面接触冲击产生的全部被动机械载荷。KFE 的 40 N·m 按理想 2:1 减速对应电机输出轴 20 N·m。

以下尖峰数据为旧 Colt 的历史复现，用于解释限幅设计；final_rc 的本轮结果见文末。
旧配置达到 30 N·m 的代码原因包括：URDF 和 WBC 本身允许 30 N·m；起立 PD 不经过 WBC；
WBC 只约束前馈力矩，而执行端还会叠加速度反馈力矩。
在保留旧起立参数、但已经启用 20 N·m 硬保护的复测中，右后髋部 HAA 在起立后约 0.37 秒出现
约 −8.91 rad/s 的反馈角速度，位置项约 3.90 N·m、速度项约 26.52 N·m，总请求约 30.42 N·m。
这是起立 PD 的瞬态请求；本次实际输出已被截为 20 N·m。
原速度反馈由角度差分得到，对接触过程中的位置变化敏感，因此记录中的反馈速度不应直接当作独立实测的真实电机转速。
旧 Colt 复测时将起立轨迹从 3 秒放慢到 5 秒、Kp 从 60 降为 40、Kd 从 3 降为 1.5，以减少冲击请求。当前 final_rc 按最新配置使用 5 秒起立、Kp=300、Kd=3，最终力矩仍受各关节上限约束。

当前保护分三层：

- `final_rc.urdf` 的 HAA/HFE `effort=20`，KFE `effort=40`。
- WBC 为速度反馈预留力矩预算，约束 `−L ≤ τ前馈 + τ速度反馈 ≤ L`（HAA/HFE 的 L=20，KFE 的 L=40）；保留原有名义前馈动力学和反馈作用。
- `LeggedHWSim` 在发送命令前，再对 **位置 PD + 速度 PD + 前馈之和** 限幅，取各关节 URDF 上限与 `gazebo/effort_limit=40` 中更小的值（因此 HAA/HFE 仍为 20）；非有限请求输出零力矩。

查看诊断：

```bash
rostopic echo -n 1 /torque_diagnostics
```

`requested_effort` 是限幅前请求，`applied_effort` 是最终发送值，`measured_effort` 是 Gazebo 执行反馈。
`peak_applied_effort`、`peak_measured_effort` 从本轮仿真初始化开始逐执行周期累计，必须分别不超过该关节的 `limit`（20 或 40 N·m）。
`saturation_count` 统计发生最终限幅的次数；`peak_phase` 为 0（未驱动）、1（起立 PD）、2（MPC/WBC），
`peak_time`、`peak_position_term`、`peak_velocity_term`、`peak_feedforward` 对应各关节最大请求时刻。
已有模型实例不会自动更新 URDF 限制；修改后需重新编译并完整退出、重新启动仿真。

执行端限幅有独立边界测试，覆盖正负叠加超限、极小超限、20/40 N·m 区分、正常命令和非有限命令输出零：

```bash
catkin build legged_gazebo --no-deps -j2 -p1 --make-args legged_torque_limit_test
rosrun legged_gazebo legged_torque_limit_test
```

### final_rc 模型迁移与验收

新模型使用独立的 `src/final_rc/config/{task,reference,gait}.info`，不再读取旧 Colt 配置。
新 URDF 的大腿、小腿长度均约 0.20 m；质量总和为 10.65607088 kg。
名义关节角取 `[0, π/4, −π/2] rad`（即 0°、45°、−90°）时，足球最低点落在 z=0 对应的基座高度约为
`0.20*cos(45°) + 0.20*cos(45°−90°) - 0.0585 + 0.019 = 0.2433427 m`。
按 2026-12-29 确认的大腿 45°、小腿 −90°，参考高度设为 **0.2433427 m**；现有前进脚本及验收窗口 0.235–0.26 m 仍覆盖该高度。

旧 Colt 的站立、位移和力矩测试数据不能作为 final_rc 的通过依据。新模型的本次验证结果见下文更新记录。

## bound 前进（实验版）

新增前后腿成对运动的低速 bound 模板。先完整退出旧仿真，按前文编译 `legged_controllers` 和 `final_rc`，重新启动并手动起立；待 MPC/WBC 接管、机器人站稳后运行：

```bash
rosrun final_rc bound_forward.py --speed 0.03 --duration 5 --ramp 3
```

脚本与 trot 共用等待站稳、速度渐变、中断减速、零速度保持及回到 stance 的流程；正常完成后输出 `Returned to stance`。
bound 默认速度为 0.03 m/s，初版参数上限为 0.15 m/s；trot 的参数上限仍为 1.0 m/s。
两种脚本不能同时运行，也不要同时使用其他 `/cmd_vel` 发布节点。

| 项目 | 初版配置 |
|---|---|
| 支撑序列 | 后双腿 LH+RH（模式 3）→ 四足（15）→ 前双腿 LF+RF（12）→ 四足（15） |
| 周期 | 0.60 s；前/后双腿支撑各 0.12 s，两段四足过渡各 0.18 s |
| 腾空 | 无主动腾空相位；这是带四足过渡的低速 bound 原型 |
| 抬脚 | 沿用 `task.info` 的 0.04 m；0.12 s 摆腿按 `swingTimeScale=0.15` 缩放，目标抬高约 0.032 m |
| 力矩限制 | HAA/HFE 20、KFE 40 N·m；继续由 WBC 和执行端共同约束 |

步态参数在 `src/final_rc/config/gait.info` 的 `bound` 中，修改后重新启动加载。
原生切换服务为 `/final_rc_gait/set_bound`：`data: true` 选择 bound，`data: false` 返回 stance。开始 bound 仍要求 MPC/WBC 已就绪。

自动化验收可在新启动、尚未手动起立的仿真中运行：

```bash
python3 -B src/final_rc/test/trot_integration.py --gait bound --start-controller --speed 0.03 --duration 5
```

已经起立时去掉 `--start-controller`。测试额外要求实际出现后双腿、前双腿两种支撑，四足均有离地，并在结束后回到静止 stance。
此入口不会启用实机电机控制；动态仿真验收结果记录在后文。

## 模型和参数约定

| 对象 | 当前约定 |
|---|---|
| URDF | `src/final_rc/urdf/final_rc.urdf`，Gazebo 与 MPC 使用同一文件 |
| 基座 / IMU link | `base` / `base_imu`（由新导出名称适配） |
| 驱动关节向量 | LF、LH、RF、RH，每条腿 HAA、HFE、KFE |
| 接触力与足端向量 | LF、RF、LH、RH，足端 link 为 `*_FOOT` |
| 足端固定关节 | `*_foot_fixed`，与足端 link 分开命名 |
| 生成时姿态 | 基座高度 0.28 m（原 0.08 m 增加 0.20 m），每条腿 `[0, 1.4, -2.6]` rad，随后无动力自然下落 |
| 起立目标关节角 | 每条腿 `[0, π/4, −π/2] rad`，即 0°、45°、−90° |
| 起立过渡 | 5 秒平滑关节 PD（Kp=300、Kd=3）；姿态稳定 0.5 秒后交接 MPC + WBC |
| 基座参考高度 | 0.2433427 m，`src/final_rc/config/reference.info` 的 `comHeight` 实际作用于基座原点 |
| 足端半径 / 最终力矩上限 | 0.019 m / HAA、HFE 20 N·m；KFE 40 N·m（与 URDF 和执行端一致） |
| CppAD 模型目录 | `/tmp/legged_control/final_rc_v1` |

质量、惯量、几何和驱动关节坐标轴保留导出数据；基座 `baselink → base`、IMU `imu_Link → base_imu`、足端 `C_*_FOOT → *_FOOT` 已适配控制器和 TF；网格文件名保持原样。
Gazebo IMU 句柄和采样 link 均为 `base_imu`；保留 CAD 中相对基座的 0.0215 m 安装偏移。估计器没有补偿该平移偏移，动态运动前需进一步评估。
控制器按 Pinocchio 实际广义坐标索引获取关节句柄，不再假定硬件句柄的排列顺序。
Gazebo 对有限位转动关节直接读取实际角度分支，避免深度弯曲时反馈多出 `2π`、导致起立 PD 选错转向。

参数入口（均使用 final_rc 新模型）：

- `src/final_rc/config/initial_pose.yaml`：生成模型时的低姿态，区别于站立目标。
- `src/final_rc/config/gazebo.yaml`：IMU、接触与执行延迟。
- `src/final_rc/config/task.info`：MPC、WBC、自碰撞与估计参数。
- `src/final_rc/config/reference.info`：默认关节角与目标高度；同目录 `gait.info` 提供 stance 和 trot。

`src/final_rc/config/initial_pose.yaml` 定义无动力生成姿态；`config/task.info/initialState` 与 `reference.info/defaultJointState` 定义 MPC 名义站姿，两者不要求相同。
改变站立目标时，应同步核对这两份 `.info` 中的姿态和高度，以及前进/验收脚本中的高度窗口（当前 0.235–0.26 m）；`task.info/standup` 配置过渡时间与 PD 增益。
单独使用 `gazebo.launch` 时，其 `spawn_model -J` 参数也需同步。重新从 SolidWorks 导出会覆盖适配内容，需要重新核对命名、transmission 和 Gazebo 插件。

## KFE 反向 2:1 减速

四条腿的 KFE 均增加外置齿轮组：电机输出轴转 2 圈，小腿关节转 1 圈，且正方向相反。
URDF 中四个 `*_KFE_transmission/actuator/mechanicalReduction` 均为 **−2**；HAA/HFE 仍为 1。
这里 actuator 采用“电机内置减速器之后的输出轴”约定。设其角度/速度/力矩为 `q_m、dq_m、τ_m`，小腿关节侧为 `q_j、dq_j、τ_j`，理想关系为：

```text
q_j = −q_m / 2        dq_j = −dq_m / 2        τ_j = −2 τ_m
q_m = −2 q_j         dq_m = −2 dq_j          τ_m = −τ_j / 2
```

这不改变 URDF 的关节正方向、几何或名义站姿：目标高度仍为 **0.2433427 m**，KFE 目标仍为 **−π/2 rad（−90°）**。
Gazebo `LeggedHWSim` 当前直接施加关节侧力矩，MPC/WBC 也使用关节量，不在这条仿真路径中再乘一次 −2。
该模型没有额外模拟齿轮效率、齿隙和电机转子反射惯量。

串口离线调试工具新增 [final_rc_motors.csv](motor_control/config/final_rc_motors.csv)：KFE 使用 `direction=-1, external_reduction=2`，HAA/HFE 使用 `+1, 1`。
宇树 SDK 使用转子量，工具将其与内置 6.33 相乘，KFE 总减速比幅值为 **12.66**；位置、速度、力矩、Kp/Kd 和反馈均按该总比换算。
旧 `motors.csv` 保持原来的电机输出轴约定。先按串口工具 README 编译，查看新映射时使用：

```bash
motor_control/build/motorctl map --config motor_control/config/final_rc_motors.csv
```

此命令仅显示配置，不连接电机。串口工具的完整说明见 [motor_control/README.md](motor_control/README.md)。
该工具仍独立于 ROS 控制器，编码器零位尚需标定，不能据此认为实机站立/trot 已经接通。

## 检查与限制

```bash
check_urdf src/final_rc/urdf/final_rc.urdf
rosservice call /controller_manager/list_controllers
rostopic echo /legged_robot_mpc_observation
rostopic echo /joint_states
```

站立时应有 24 维 MPC 状态，基座高度在 `state.value[8]` 附近，目标约 0.2433427 m；四足接触模式为 15。
站立稳定前不要发布移动速度或切换动态步态。当前只配置平地低速直线 trot，未验证转弯、复杂地形或实机。
当前关节限位为 HAA/HFE 的 ±3.14 rad、KFE 的 −2.77 至 3.14 rad。软件已将最终驱动力矩限制为 HAA/HFE 20 N·m、KFE 40 N·m，机械限位与速度上限仍需结合实际电机与结构确认。
WBC 求解失败或检测到非有限状态时会停止控制并清零命令；这不保证失去控制后机器人仍能站立。
线程实时优先级设置失败时使用普通调度，本次不修改系统权限。KDL 的根 link 惯量提示不影响 Pinocchio 读取该惯量。

## 2026-12-28 仿真验收记录（历史参数）

2026-12-28：final_rc 的 URDF 解析、名义站姿正运动学、相关包编译及脚本/launch 语法检查通过。
当次验收配置为参考高度 **0.247 m**、四个 KFE 外置传动比 **−2**，关节侧力矩上限 **HAA/HFE 20、KFE 40 N·m**。
真值和 Kalman 各从无动力趴姿起立，保持站立 20 秒，再验证 0.08 / 0.15 m/s 前进、Ctrl+C 停车及速度源丢失，共 **8 项仿真验收通过**。

| 估计模式 | 20 秒站立实际高度 / m | 0.08 m/s 实际前进 / m | 0.15 m/s 实际前进 / m | HAA/HFE 执行峰值 / N·m | KFE 执行峰值 / N·m | 限幅次数 |
|---|---|---|---|---|---|---|
| 真值 | 0.242536–0.242613 | 0.9331 | 1.7254 | 12.6907 | 22.6343 | 0 |
| Kalman | 0.242640–0.242727 | 1.0095 | 1.8929 | 15.2018 | 26.9955 | 0 |

累计按执行周期核对 **264703** 次更新；各关节输出和 Gazebo 执行反馈均未超过对应上限，所有行走测试均返回静止四足 stance。
位移包含加减速段；表中力矩使用每个执行周期累计的诊断峰值，不能用低频关节状态采样替代。
20 秒站立窗口在各模式首次起立后验收；后续连续行走案例各复查 2 秒站立。正式配置保持 CppAD 强制重新编译。

执行限幅的 **5 项边界测试通过**，包含 KFE ±40 与 HAA/HFE ±20 的区分。
串口工具的 C++ 换算/协议测试、**11 项伪串口测试**以及 4 项离线 CLI 上限检查通过；没有连接真实电机。

上述历史 8 项验收使用生成高度 0.08 m 和当时的 URDF，原始模型指纹保留在报告中。随后生成高度提高到 0.28 m，四个 KFE 下限更新为 −2.77 rad；当前参数的动态验证见后文 2026-12-29 bound/trot 回归记录。
本轮仿真均已关闭。汇总及每项原始数据见 [validation_2026-12-28.json](src/final_rc/test/results/validation_2026-12-28.json)，其中记录模型、任务和参考配置的 SHA-256。
旧 Colt 历史问题及此次迁移调试记录见 [problem.md](problem.md)。

## 2026-12-29 站姿更新

四条腿的站立目标统一为 HAA=0°、HFE=45°、KFE=−90°，基座参考高度为 **0.243342712475 m**。
起立 PD 按用户最新配置设为 **Kp=300、Kd=3**，过渡时间保持 5 秒。
`config/reference.info` 和 `config/task.info` 的名义关节角及高度已同步；生成高度仍为 0.28 m，KFE 反向 2:1 传动和 20/40 N·m 关节限幅保持原配置。
已核对四条腿的名义足端正运动学、关节限位以及配置一致性；当前 0.235–0.26 m 站立验收窗口包含该参考高度。
该站姿与当前起立增益已在后文的 bound/trot 回归中验证；旧参数历史数据仍不能代替当前配置的记录。重启仿真及控制器后加载新目标。

## 2026-12-29 bound 仿真验收

使用当前参考高度 0.243342712475 m、生成高度 0.28 m、起立 Kp=300/Kd=3。
两种估计模式各验证：0.03 m/s bound 前进、0.08 m/s trot 回归、bound 行走中 Ctrl+C、bound 速度发布程序被强制结束，共 **8 项通过**。
每种模式首次从无动力趴姿起立后验收 20 秒站立；后续案例各复查 2 秒站立。前进匀速段 5 秒，加减速各 2 秒；位移包含完整切换与停车过程。

| 模式 | bound 实际前进 / m | bound 最大倾角 / ° | trot 回归前进 / m | HAA/HFE 累计执行峰值 / N·m | KFE 累计执行峰值 / N·m | 限幅次数 |
|---|---|---|---|---|---|---|
| 真值 | 0.1667 | 3.408 | 0.5267 | 14.4425 | 39.9349 | 0 |
| Kalman | 0.1788 | 3.417 | 0.5755 | 14.1910 | 38.9213 | 0 |

两种模式均检测到实际后双腿支撑（3）、前双腿支撑（12）及四足过渡（15），四足均有离地，结束后返回静止 stance。
每个执行周期累计的输出及 Gazebo 执行反馈均不超过对应关节 20/40 N·m 上限；KFE 的部分瞬态已接近 40 N·m，当前仅按实验版低速 bound 使用。
此次不包含腾空 bound、超过 0.03 m/s 的 bound 或实机验收；trot 的 1 m/s 参数上限也不等于该速度已验证。
两项相关包构建、脚本/launch 语法与 catkin 命令入口检查通过，5 项命令行边界检查确认 trot 保留 1.0 m/s 上限、bound 使用 0.15 m/s 参数上限。

本次仿真已关闭。配置指纹、各项原始数据和汇总见 [bound 验收记录](src/final_rc/test/results/bound_2026-12-29/validation.json)。
