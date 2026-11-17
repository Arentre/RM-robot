# GM6020 双轴云台实物辨识与调参步骤

> 下面包含旧轻载台架的历史数据。新大惯量平台的入口、47 列遥测兼容及推荐顺序见 [README](README.md)，旧模型的电流换算和 30° 扫参结果不能直接用于新平台。


本文对应当前工程的 USB CDC 安全试验固件和 MATLAB R2024a 脚本。编译、烧录由操作者完成；MATLAB 试验在烧录成功后进行。

## 1. 本次固件提供的保护

- 上电默认 `RELAX`，没有电机电流指令。
- `ENABLE=1` 把当前姿态锁存为试验原点，Yaw 使能，Pitch 保持关闭。
- 串口目标持续保持，无需 `PING`；串口静默或 USB 断开不会自动放松。发送 `STOP` / `ENABLE=0` 或触发运动保护才会放松；重新上电仍默认放松。
- Yaw 单条相对指令最大 30°，目标累计最大 ±35°，实际行程超过 ±40°停机。
- Pitch 单条相对指令最大 2°，目标累计最大 ±5°，实际行程超过 ±7°停机。
- Yaw 角速度超过 6 rad/s（约 344°/s）、启用的 Pitch 超过 3.5 rad/s（约 200°/s）、反馈不是有限值或 Pitch 超过 ±70°都会停机。
- 串口模式下 Yaw 输出最大 0.15，约等于 0.45 A 指令；Pitch 最大 0.10，约等于 0.30 A 指令。
- MATLAB Yaw 阶跃默认 30°，仍保持 180°/s、0.45 A 反馈和 0.15 输出限制；Pitch 默认 0.5°。异常时立即发 `STOP`。

停机码：

| 码 | 含义 |
|---:|---|
| 0 | 无故障 |
| 1 | 收到 `STOP` 或 `ENABLE=0` |
| 2 | 旧版通信超时码，当前固件保留编号但不再触发 |
| 3 | Yaw 实际行程超限 |
| 4 | 角速度超限 |
| 5 | IMU 反馈无效 |
| 6 | Pitch 绝对角保护 |
| 7 | Pitch 实际行程超限 |

## 2. 编译和烧录前

需要纳入 Keil 工程并重新编译的源码是：

- `User/device/can.c`、`User/device/can.h`
- `User/module/gimbal.c`、`User/module/gimbal.h`
- `User/task/ctrl_gimbal.c`
- `User/task/info.c`

编译时确认没有新增错误；烧录后先不要打开 VOFA+，避免 COM 口被占用。机械上保证 Yaw 原点两边至少各有 45°空余，线束不会被拉紧；Pitch 负载必须可由手托住。准备随时断开电机电源。

GM6020 手册给出的电流指令范围是 `-16384..16384` 对应 `-3..3 A`。反馈报文只说明字段为“实际转矩电流”，未单独给出比例。本工程暂按同样的 ±3 A 比例换算，因此实物辨识结果必须再和可信电流测量核对。

## 3. 烧录后的只读预检

在 MATLAB 命令窗口执行：

```matlab
cd('D:\Desktop\RM电控\全向轮哨兵\Utils\Matlab\Simulink\Gimbal2Axis')
serialportlist("available")
s = serialport("COM7",115200);   % 改成实际端口
report = preflight_gimbal_hardware(s,3);
```

已经有 `s` 时直接传对象，不要再次写 `serialport(s,115200)`。预检先发送 `STOP`，只读取 35 通道遥测，不会使能电机。它检查：新固件字段、两轴未使能、停止状态输出、静止角速度、CAN 温度反馈、电流反馈和 MCU 遥测频率。

如果端口被占用：

```matlab
clear s
```

关闭 VOFA+、串口助手或其他 MATLAB 会话后再重新创建连接。

## 4. Yaw 小角度检查和辨识

先让线束有余量并把 Pitch 支撑好：

```matlab
signCheck = run_gimbal_bench_test(s,2.0); % 首次只确认方向和闭环极性
yawRun1 = run_gimbal_bench_test(s,30.0);
yawId1 = identify_gimbal_yaw(yawRun1);
yawRun2 = run_gimbal_bench_test(s,30.0);
yawId2 = identify_gimbal_yaw(yawRun2);
```

只有首次方向检查使用 2°。确认目标和反馈同向后，正式辨识过程是：原位保持 1.5 秒、Yaw +30° 保持 4.5 秒、`CENTER` 精确回到启用原点并保持 4.5 秒、`HOLD`、`STOP`。曲线和 CSV 自动保存在当前目录。

检查以下结果：

- 目标与反馈方向一致，没有向相反方向加速。
- `YawTravel_deg` 不超过 ±35°，角速度、电流和温度没有触发保护。
- 两次 `J_kg_m2`、`B_Nm_s_rad` 均为正，`B0_rad_s2_per_command` 差异建议小于 30%。
- `ValidationRelativeRmse` 越小越好，首轮建议小于 0.20。恒定输入时 `ValidationR2` 可能没有统计意义，应结合相对 RMSE 和曲线判断。

辨识首先使用 System Identification Toolbox：把正向阶跃和回中数据重采样成 `iddata`，通过 `tfest` 拟合一阶角速度/电流传递函数 `Kt/(J*s+B)`，再用 `compare` 做独立阶段验证。同时使用下式的积分回归交叉核对：

```text
Kt * (i - i_bias) = J * dω/dt + B * ω
Kt = 0.741 N·m/A
b0 = Kt * 3 / J
```

## 5. Yaw 扫频辨识

2026-10-06 的摩擦补偿试验已随外部前馈一起删除，历史数据只作参考。当前控制器只保留 ESO，摩擦、重力和参数失配都由 `z3` 估计。

早期30°单阶跃数据的 `tfest` 独立验证拟合为负。后续改用 STM32 500 Hz控制任务内部生成的 `YCHIRP=UP/DOWN`：幅值 ±5°、频率 `0.2～2 Hz`、时间20秒。上扫频和下扫频分别用于估计与验证。闭环三阶模型双向验证约为 `70.7%/66.3%`；电流到角速度模型两次得到的 `b0≈182.5` 差异约 `0.054%`。该值现作为默认 `b0`；早期试写触发角速度保护，是当时跟踪微分器和输出上限配置造成的，不是 b0 本身错误。

## 6. Yaw 运行时扫参

扫频采集和模型比较：

```matlab
up = run_gimbal_chirp_test(s,"up");
down = run_gimbal_chirp_test(s,"down");
idResult = identify_gimbal_yaw_chirp(up,down);
modelSummary = evaluate_gimbal_chirp_models(up,down);
```

以扫频辨识的 `b0` 为基础，通过受保护的阶跃试验逐级比较 `wc/w0`。当前默认参数：

```text
b0=182.5, wc=20, w0=80, out_limit=0.5
```

运行时扫参：

```matlab
yawSummary = tune_gimbal_yaw(s,yawId2.RecommendedB0_rad_s2_per_command,[10 15 20 25]);
```

脚本逐项写入 `YPARAM=b0,wc,w0,out_limit`，并按 `w0=4*wc` 配套，每组做一次受保护的往返，按末端误差、超调、峰值角速度和电流评分。选择结果只保存在 RAM；断电后恢复源码默认值。

参数含义：

| 参数 | 含义 | 调大后的主要影响 |
|---|---|---|
| `b0` | 被控对象输入增益估计 | 必须优先由惯量或辨识得到，不用于盲目追速度 |
| `wc` | 控制带宽 | 响应更快，噪声、电流和振荡风险上升 |
| `w0` | 扰动观测器带宽 | 扰动估计更快，过大时放大测量噪声 |
| `out_limit` | 归一化电流指令限制 | `1.0` 约对应 3 A；常规运行建议 0.5 |

## 7. Pitch 辨识与调参

Yaw 完成且状态稳定后，手托住 Pitch 负载再执行：

```matlab
pitchRun1 = run_gimbal_pitch_bench_test(s,2,0.40);
pitchId1 = identify_gimbal_pitch(pitchRun1);
pitchRun2 = run_gimbal_pitch_bench_test(s,2,0.40);
pitchId2 = identify_gimbal_pitch(pitchRun2);
pitchSummary = tune_gimbal_pitch(s,pitchId2.RecommendedB0_rad_s2_per_command,[6 8 10 12],2,0.40);
```

Pitch 脚本发送 `PITCH=1` 后才启用 Pitch LADRC。辨识中的 `BaselineCurrent_A` 同时包含重力矩、装配偏置和电流零偏。单次试验的角度变化只有 2°，算法把这段范围内的重力矩近似为常量；要分离重力和常值偏置，必须在上下多个姿态分别采集。

如果 Pitch 使能后缓慢下坠，保持托住负载并让保护或 `STOP` 放松，不要直接提高输出上限。先检查重心、方向、电流比例和基线电流，再决定是否扩大试验范围。

## 8. 固化参数

确认独立验证数据也稳定后，把选出的 Yaw/Pitch 参数写回 `User/module/control_params.c` 中：

```c
volatile LADRC_Params_t gimbal_ladrc_yaw_param = {.b0 = ..., .wc = ..., .w0 = ..., .out_limit = ...};
volatile LADRC_Params_t gimbal_ladrc_pit_param = {.b0 = ..., .wc = ..., .w0 = ..., .out_limit = ...};
```

随后由操作者重新编译、烧录，再运行一次只读预检和小角度验证。不要直接把扫参中的高带宽组写入源码而跳过独立验证。

## 9. 手动串口命令

```text
STOP / ENABLE=0
ENABLE=1
PING
HOLD
CENTER
GET
YAWREL=1
YAW=绝对角度
YAWABS=绝对角度
PITCH=0 / PITCH=1
PITREL=0.5
YPARAM=b0,wc,w0,out_limit
PPARAM=b0,wc,w0,out_limit
STICKFF=0 / STICKFF=1
```

所有命令不区分大小写。`yaw=角度` 与 `yawabs=角度` 等价，使用 IMU 绝对角度，接受 -180°～360°；回执归一化到 [0°,360°)。重复发送同一绝对目标不会累加。`yawrel=角度` 则相对收到指令时的反馈角设置目标，重复发送可能继续增加行程。

Yaw 绝对角命令受使能原点 ±35°限制，实际行程超过 ±40°停机。控制器使用圆周最短误差，例如从 350° 到 10° 是 +20°。此绝对角度不是地理航向，IMU 零点可能在重启后改变。先 `enable=1`，再发送目标，无需循环发送目标或 `ping`；每条指令以回车或换行结束。`center` 回使能位置，`stop` 放松。固件超速阈值改变不代表 MATLAB 脚本的 180°/s 停机阈值也改变。
