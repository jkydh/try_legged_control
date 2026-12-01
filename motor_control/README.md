# Colt 电机通信诊断（待实机验证）

本工具按官方 SDK 的 GO-M8010-6 协议编译；使用前必须确认铭牌型号。它不是 ROS 控制器，不会自动扫描或启动电机。`--send-brake` 会向指定电机发送一次 SDK 的 BRAKE 模式命令，不是被动读取；其实际机械行为需按电机手册及现场状态确认，先固定机器人、卸载并确保急停可用。不要在机器人依靠电机支撑时执行。

SDK 来源：https://github.com/unitreerobotics/unitree_actuator_sdk ，检查过的版本 `5b79a42d81cd69adac1367db79efdb972a898fd1`。默认使用项目内保存的 SDK；如需使用其他 SDK，可在构建时设置 `UNITREE_SDK_ROOT`：

```bash
cmake -S motor_control -B motor_control/build
cmake --build motor_control/build
```

确认型号、总线、供电、方向和机械安全后，单个电机示例（需要串口权限）：

```bash
motor_control/build/colt_motor_probe --send-brake /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0 2
```

串口当前按用户提供的连接对应：接口 00 LF（HAA 2，HFE 0，KFE 1）；01 LH（5，3，4）；02 RF（8，6，7）；03 RH（11，9，10）。固定路径对应当前这台转换器的序列号，换设备需重新核对；尚未通过电机反馈验证。SDK 默认 4 Mbps、8N1。输出为 SDK 转子侧值，不是标定后的关节值。不要使用宇树 SDK 的运动示例直接驱动整机。

四路通信测试：`python3 -B motor_control/test_motors.py --list` 只显示映射；加 `--send-brake` 才会发送命令，需要串口权限。四个线程分别负责四条腿，同一总线的电机按顺序测试，出现错误后不再安排后续命令，但其他线程已在进行的命令可能完成。每次测试都单独打开关闭串口，适合通信检查，不是连续实时控制循环。

完整闭环控制还需要逐关节方向、零位、传动关系、接触传感器与 IMU 接入、超时和失联保护，以及实机验证；本工具没有实现这些功能。

## 每次上电后的零点记录

将 12 个关节摆到各自的机械零位，固定并保持静止后执行 `sudo python3 -B motor_control/refresh_zero.py --confirm-all-at-zero`。工具对每个电机读取 5 次，全部成功且稳定后更新 `calibration/zeros.json`，旧记录另存；已确认的方向按关节名、ID 和通道保留。读取会发送 BRAKE 模式命令。该操作需要机械零位由操作者确认；代码无法从串口可靠获知电机单独断电事件或自动判断当前机械位置。电机上电但未重新记录零点时，不要把旧位置读数视为有效的本次零点。

## 四路频率测试

固定并卸载机器人后，运行 `sudo motor_control/build/colt_motor_rate --send-brake-seconds 5 --latency-zero`。四线程各管理一条总线，每腿依次收发三个电机，目标周期 1.9 ms，数据使用 SDK 编解码并检查完整反馈及错误码。`--latency-zero` 临时清除 FTDI 的 low_latency 标志并设置 0 ms 接收延迟，正常退出时尝试恢复原设置；异常终止或断电不保证恢复。程序发送 BRAKE 命令，任一电机通信错误时停止；这不是闭环控制。

用户提供的 Jetson Orin Nano Super 测试输出：2026-11-28，四路 FT4232H，5 秒，每个电机 2632 次有效反馈、约 526.31 Hz，失败 0，四条总线周期超时 0；各电机最大单次往返 0.38–0.82 ms。结果仅覆盖该次空闲环境下的 BRAKE 命令通信，不代表长期稳定性、带负载表现或实时控制保证。

## 四条腿 HAA 相对运动测试

编译后，`motor_control/build/colt_four_leg_haa --preview motor_control/calibration/zeros.json` 可在不打开串口的情况下检查目标和标定。机器人固定、关节活动范围安全且急停可用时，`sudo motor_control/build/colt_four_leg_haa --confirm-fixed-four-haa-10deg motor_control/calibration/zeros.json` 从各 HAA 启动时的位置开始：LF/RH 逆时针 10°，LH/RF 顺时针 10°。各腿各一个线程，同一总线顺序交换三个电机；HFE/KFE 处于 BRAKE 模式。10 秒轨迹，四腿到位并稳定 0.5 秒后停止，最晚 20 秒停止；SDK 转子侧 Kp=1、Kd=0.04。启动前需全部反馈正常，反馈异常或达到速度、位置、反馈力矩检查阈值后各线程尝试停止。程序检查的 5 N·m 为由转子反馈估算的输出侧力矩，并非硬件限幅。输出含各腿反馈次数、起始和停止前转子读数及停止确认；任一停止未确认应断电。每次执行都以当前位置为新起点，不要为了重试而盲目重复运行。
