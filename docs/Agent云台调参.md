# Agent 云台调参操作说明

适用于本仓库的 RM-C、GM6020 双轴云台。当前是重装后的大惯量平台，旧轻载台架数据只作对比。Yaw 有滑环；Pitch 重装后需核对方向和上下机械行程。

底盘和 Yaw 接 CAN1（Yaw 电机 ID5，反馈 `0x209`），Pitch 接 CAN2（电机 ID6，反馈 `0x20A`）。云台只用 GM6020 电流控制帧 `0x2FE`，两条总线各自发送，只填写本轴的 ID 槽位。CH8 在中位时，CH7 低位为独立模式、中位跟随云台、高位预留并保持独立模式；CH8 两端仍优先自旋。

按 GM6020 v1.4 手册，橙灯常亮表示电流模式收到了电压指令，橙灯每秒闪两次表示总线上有重复 ID。若 Yaw 仍报电压指令，确认板上已烧录当前固件，再在 CAN1 抓标准数据帧 `0x2FF`，排查其他发送节点。底盘使用 `0x200`；保留的拨弹和摩擦轮 `0x1FF` 发送路径配置在 CAN2，当前没有启动。

## 参数和命令在哪

| 目的 | 入口 | 说明 |
| --- | --- | --- |
| 固件默认参数 | `User/module/control_params.c` | 双轴二阶 LADRC，Yaw `b0=182.5,wc=20,w0=80,limit=0.5`，Pitch `b0=278,wc=12,w0=48,limit=0.5`。 |
| 当前控制逻辑 | `User/module/gimbal.c`、`User/component/ladrc.c` | 位置和速度都使用实测反馈，扩张状态观测器估计摩擦、重力和参数失配；没有外部前馈或输出滤波。 |
| USB 调试与遥测 | `User/task/info.c` | `HELP` 查命令；`GET` 查当前运行参数；`CANSTAT` 查邮箱和恢复状态；`FAULT` 查最近一次保护快照。 |
| 保护与停机 | `User/task/ctrl_gimbal.c` | 根据当前代码和故障快照定位，不能仅凭“没动”判断过流。 |
| MATLAB 采集与整定 | [MATLAB 调参说明](../Utils/Matlab/Simulink/Gimbal2Axis/README.md) | 兼容 47 列 FireWater，脚本接受串口对象 `s`。 |

USB 命令以换行结束。记录 `GET` 中的 `yp=b0,wc,w0,out_limit` 和 `pp=...`；不能把源码默认值当成设备当前值。涉及 EmberProbe 的实时读写时，按仓库 `.agents/skills` 中相应技能操作，并确认 ELF 与板上固件一致。通过 USB 或 EmberProbe 修改的普通控制参数只在 RAM 生效。

## 摇杆前馈对照

- 默认 `STICKFF=1`。控制器不使用跟踪微分器，也没有摩擦、重力、dither 或输出滤波等外部补偿；这些量由 ESO 的 `z3` 统一估计。
- 同一份平滑后的摇杆角速度用于积分目标角和微分项参考。当前最大指令速度为 Yaw 4 rad/s、Pitch 2 rad/s；摇杆回中或 50 ms 无新帧时参考角速度归零。Pitch 在目标或反馈到达限位时取消向外的速度前馈。`STICKFF=0` 时微分项参考为零，目标角的生成不变。
- 要比较开关效果，退出 USB 接管和自瞄，CH7 置低、CH8 置中。保持 `b0/wc/w0/out_limit` 和起始角度一致，分别发送 `STICKFF=0`、`STICKFF=1`，只用遥控做相同的小幅拨杆、持杆和松杆动作；用 `GET` 返回的 `stickff` 确认组别。比较起动延迟、松杆后的最大过冲、回稳时间和峰值电流。`gimbal.reference_rate[i]` 是本拍微分项参考，单位为 rad/s；FireWater 字段不变。

## 按顺序试验

1. **区分操作范围。** 没有当前带电试验请求时，先检查代码、已有日志和编译结果。固件编译产物为 `build/Debug/DevC.elf`；不要自动烧录、使能或改 Flash。
2. **准备有监督的试验。** 让遥控进入卸力档，退出自瞄与其他上位机控制。核对电机方向、姿态反馈和机械空间，保留现场可用的停机手段。Yaw 用 `ENABLE=YAW`；`ENABLE=1` 会开双轴。Pitch 卸力时托住机构，用 EmberProbe 读取 `gimbal.feedback.eulr.imu.pit`（弧度）核对方向和两端行程。方向软限位为 ±70°，只限制向外输出，允许向内回收。
3. **采样辨识。** 该轴保持默认控制，不需要关闭任何补偿。Yaw 先做 2° 小阶跃，然后用 `run_gimbal_chirp_test(s,"up",0.45)` 和 `run_gimbal_chirp_test(s,"down",0.45)` 各采一组。Pitch 确认能安全运动后，从相同中间姿态做两组 `run_gimbal_pitch_bench_test(s,2,0.40)`。脚本暂时降低限幅并读回核对，试验结束发 STOP 并尝试恢复；原限幅更低时不会自动提高。
4. **验证和整定。** 先用 `identify_gimbal_physical("Yaw",up,down)` 拟合电流驱动的转动模型。Pitch 用 `identify_gimbal_physical("Pitch",estRuns,valRuns)`，估计组和验证组各自包含多个安全姿态、不同速度的独立往返数据。单一姿态的两组小阶跃仍可用 `identify_gimbal_pitch(p1,p2)` 估计局部 `b0`。只有 `Reliable=true` 且 `RecommendedB0_rad_s2_per_command` 有效时才纳入阶跃候选，按到位、超调和回中误差筛选。把辨识出的 `b0` 写入 `YPARAM`/`PPARAM`，再用 `tune_gimbal_yaw` 或 `tune_gimbal_pitch` 扫 `wc`，`w0` 由脚本按 4 倍 `wc` 写入。
5. **复测。** 选中参数后保持 `b0/wc/w0/out_limit` 不变，做同方向的 2° 和 30° 往返各两次，记录到位误差、超调、峰值角速度和峰值电流。Pitch 还要在上下两个姿态各复测一次，确认重力矩变化仍能被 ESO 吸收。

## 写入参数时核对单位

- `YPARAM=b0,wc,w0,out_limit`、`PPARAM=b0,wc,w0,out_limit`：`b0` 是归一化指令到角加速度的估计增益，单位 rad/s²/单位指令；`wc/w0` 为弧度每秒；`out_limit` 为 0 到 1 的归一化上限。它是允许值，不是要求电机一直输出该电流。
- `wc` 决定闭环带宽，`kp=wc²`、`kd=2*wc`；`w0` 决定扰动估计速度，建议取 3~5 倍 `wc`。500 Hz 下 `w0` 不要超过 200，否则离散观测器会放大陀螺噪声。
- `out_limit=0.5` 约对应 1.5 A；`1.0` 是 GM6020 峰值 3 A，只允许短时使用。
- 每次只改可解释的一组参数，记录原值和新值并读回。保存默认值前，至少保留一组独立复测的 CSV，记录轴、起始姿态、激励、峰值输出、反馈电流、到位误差和故障码。确认后再修改 `control_params.c` 并编译。

## 失败时怎么处理

先停机并读取 `FAULT`，保留失败时的原始遥测和回包；不要清除记录后自动重试。查清是主机限幅、固件保护、指令未确认、反馈停更还是机构未起动，再选择下一步。台架脚本当前会监测约 1.60 A 的反馈门槛；它独立于固件的 5 A 持续过流判停。电流反馈按当前 CAN 标度换算，不能拿它当校准仪表读数。不要为跑通试验移除温度、速度、CAN 或 Pitch 限位保护。

CAN 任务仍以 1 kHz 处理接收和检查状态，Yaw、Pitch 各自的 `0x2FE` 常规发送限为 500 Hz，发送时取最近一笔控制结果。常规发送至少需要两个空邮箱，非零指令转为零时可以立即使用最后一个空邮箱。用 EmberProbe 比较 `gimbal_can_tx_health` 和 `gimbal_protection_status` 的两次采样，查看入邮箱、延后和反馈帧数的增量，以及空邮箱数、`TSR`、`ESR` 和 MCU 接收队列溢出计数。

排查 LADRC 时同时记录 `gimbal.ladrc[i].output`（限幅后的控制器输出）、`gimbal.ladrc[i].z3`（估计总扰动，单位 rad/s²）和 `gimbal.reference_rate[i]`（微分项参考，单位 rad/s）。观测器输入取自该轴最近成功入 CAN 发送邮箱的 `gimbal_can_tx_health[i].last_enqueued_output`，换算为控制器方向后使用；入邮箱延后或失败时沿用上一次成功值。FireWater 第 35 列固定为零，仅为兼容上位机保留。比较修复前后的响应时，先保持 `b0/wc/w0` 和输出上限一致，使用相同的 Yaw 目标阶跃记录峰值电流、超调和回稳时间。

入邮箱只表示发送请求被接受。用 `TSR` 的 `TXOKx`、`ALSTx`、`TERRx` 区分完成、仲裁丢失和错误。若 `ESR.LEC=3` 或 `TEC` 持续上涨，检查接线、终端、收发器和对端 ACK；若仅邮箱余量持续偏低、延后数上涨且错误计数稳定，抓总线报文核对负载。CAN1 上观察底盘 `0x200`、Yaw 指令 `0x2FE` 和反馈 `0x209`，CAN2 上观察 Pitch 指令 `0x2FE` 和反馈 `0x20A`。

CAN 初始化对照能在同一台机器人上工作的 [Infantry_Robot](https://github.com/ggb123-seven/Infantry_Robot/tree/1e66789363dc3f92b948d88c499a26c4b5c27425)。两路均使用 42 MHz APB1、分频 3、BS1 6 TQ、BS2 7 TQ 和 1 Mbit/s，启用硬件自动重传和自动 bus-off 恢复。设置在 CubeMX 保留的初始化用户区生效。EmberProbe 可读 `CAN1.BTR` 和 `CAN2.BTR`，预期为 `0x00650002`，并核对两路 `MCR.ABOM=1`、`MCR.NART=0`。

本工程按周期从任务队列取最新电流指令。发送邮箱里的指令最多保留一个 2 ms 控制周期，过期请求取消，可用 `can_tx_expired_count` 查看次数。bus-off 中断取消该总线未发出的帧，故障总线在硬件恢复后仍等待接收机失联且串口控制停用持续 500 ms。恢复后先投递零云台指令，底盘所在总线也先投递零电流。原云台保护和故障快照继续生效。

在 EmberProbe 查看 `can_recovery_state` 和 `can_bus_off_count`，下标 0 和 1 对应 CAN1 和 CAN2。状态值为 `0` 可发送、`1` bus-off、`4` 硬件已恢复且等待控制停用。确认该路回到 `0`、反馈恢复且错误计数稳定后再接通遥控。CANSTAT 的 `recovery` 和 `bus_off` 使用同样的顺序。
