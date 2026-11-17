# 云台 LADRC 重构总结（2026-11-17）

## 1. 结论

本次把云台从“跟踪微分器 + 到位死区 + 多套外部补偿”的旧结构，精简为：

- 二阶线性自抗扰控制器：三阶 LESO + PD 反馈
- 位置和速度都直接使用实测值
- 摩擦、重力、参数失配全部交给 `z3` 估计
- 删除 TD、死区、固定摩擦、自适应摩擦、起动助力、dither、输出滤波和 PID 回退

同时修正了两个关键参数问题：

- Yaw `b0` 从 500 改为辨识值 182.5
- Pitch `b0` 从 550 改为由 0.008 kg·m² 估算的 278（仍需实机辨识）

固件编译、主机测试和 MATLAB/Simulink 仿真均已通过；**没有烧录，也没有做带电运动试验**。

## 2. 控制模型

对象按“双积分 + 总扰动”建模，`u` 为归一化电流指令：

```text
dω/dt = b0 * u + f
```

`f` 包含黏性摩擦、静摩擦、重力矩、外部扰动和 b0 失配。

控制器：

```text
z1' = z2 - β1*e
z2' = z3 - β2*e + b0*u
z3' = -β3*e
u0  = kp*(ref - y) + kd*(ref_rate - ω)
u   = (u0 - z3) / b0

β1 = 3*w0, β2 = 3*w0², β3 = w0³
kp = wc², kd = 2*wc
```

观测器输入使用上一拍真正进入 CAN 邮箱的指令，因此限幅、模式切换和保护归零都会被观测器看到。

## 3. 默认参数

| 轴 | b0 | wc | w0 | out_limit | 来源 |
|---|---:|---:|---:|---:|---|
| Yaw | 182.5 | 20 | 80 | 0.5 | 上下扫频辨识，对应 J≈0.0122 kg·m² |
| Pitch | 278 | 12 | 48 | 0.5 | 由 J≈0.008 kg·m² 估算，待实机辨识 |

- `out_limit=0.5` 约对应 1.5 A；`1.0` 为 GM6020 峰值 3 A。
- 500 Hz 下 `w0*T = 0.16`，满足离散观测器稳定性。
- 参数位于 `User/module/control_params.c` 的 `gimbal_ladrc_yaw_param` 和 `gimbal_ladrc_pit_param`。

## 4. 代码改动

### 修改

| 文件 | 改动 |
|---|---|
| `User/component/ladrc.h/.c` | 重写为无 TD 的二阶 LADRC；删除 `r`、`deadband_rad`、`v1/v2`、deadband 状态；新增参考角速度前馈 |
| `User/module/gimbal.h/.c` | 删除前馈、滤波、PID 回退、dither 和死区相关字段；两轴统一走 `Gimbal_ControlAxis` |
| `User/module/control_params.c` | 删除云台 PID 宏、摩擦/自适应/重力/dither 全局量；更新 LADRC 默认参数 |
| `User/task/info.c` | `YPARAM/PPARAM` 改为 4 个值；删除 YFF/PFF/YAF/PAF/PGRAV/PFILTER/YDITHER/YDEAD 命令；保留 47 列 FireWater 布局 |
| `cmake/rm-board-c.cmake` | 移除 `gimbal_ff.c` |
| `Utils/Tests/test_angle_track.c` | 适配新 LADRC API |
| `gimbal_tune_ladrc.m`、`gimbal_read_axis_params.m`、`tune_gimbal_yaw.m`、`tune_gimbal_pitch.m` | 参数改为 `b0,wc,w0,out_limit`，提高 wc 候选范围 |
| `build_gimbal_sim.m` | Simulink 控制器改为直反馈 + 仅 z3；J 改为辨识值 0.0122；对象加入 Stribeck 摩擦和低速粘连 |
| `pitch_hil_trial.m` | 删除已移除命令的写入与回读 |

### 新增

- `Utils/Tests/test_ladrc_core.c`：阶跃响应、常值扰动抑制、角度环绕、参考速度前馈、非法参数检查。

### 删除

- `User/component/gimbal_ff.c/.h`
- `Utils/Tests/test_gimbal_friction.c`
- `Utils/Tests/test_ladrc_deadband.c`
- `Utils/Matlab/Simulink/Gimbal2Axis/tune_gimbal_friction.m`
- `Utils/Matlab/Simulink/Gimbal2Axis/ANGLE_DEADBAND_AND_LIMITS.md`

## 5. 接口变化

- `YPARAM=b0,wc,w0,out_limit`
- `PPARAM=b0,wc,w0,out_limit`
- `GET` 返回 `yp`、`pp` 各 4 个值
- FireWater 仍为 47 列；第 35 列固定为 0，仅保留兼容
- 以下命令已删除：`YFF`、`PFF`、`YAF`、`PAF`、`AFGET`、`PGRAV`、`PFILTER`、`YDITHER`、`YDEAD`、`PDEAD` 及相关参数命令

## 6. 验证结果

### 固件编译

```text
FLASH: 168484 B / 1 MB (16.07%)
RAM:    48176 B / 128 KB (36.76%)
```

### 主机测试

```text
LADRC core tests passed
angle tracking regression tests passed
```

### MATLAB/Simulink（现有 `gimbal_2axis.slx`）

对象含黏性摩擦、Stribeck 摩擦和低速粘连，模拟真实静摩擦：

| 轴 | 上升时间 | 5% 整定 | 超调 | 稳态误差 | 峰值指令 |
|---|---:|---:|---:|---:|---:|
| Yaw | 0.204 s | 0.244 s | 0.22% | 0.008° | 0.5 |
| Pitch | 0.338 s | 0.406 s | 1.37% | −0.30° | 0.13 |

仿真对象参数：J=0.0122 kg·m²、B=0.035、重力矩 0.08 N·m（Pitch），Stribeck 摩擦按旧轻载台架归一化参数换算（Yaw Fc=0.044/Fs=0.078 N·m，Pitch Fc=0.040/Fs=0.070 N·m，vs=0.087 rad/s），仍非实测值。

Pitch 的 −0.30° 稳态误差是静摩擦决定的静态误差，不是积分漂移：控制器刚度约 `3*Kt*kp/b0 ≈ 1.15 N·m/rad`，小于 `Fs=0.07 N·m` 的偏差不会让轴脱离粘连。Yaw 刚度约 4.9 N·m/rad，因此只有约 0.008°。要提高小角度精度，只能提高 `wc`（刚度按 `wc²` 上升），或接受静摩擦带来的固有死区。这也说明删掉软件死区后，残余误差由真实摩擦决定，而不是被隐藏。

## 7. 未完成与风险

1. **Pitch 的 b0=278 是估算值**，必须用 `identify_gimbal_physical("Pitch",estRuns,valRuns)` 多姿态重测。
2. **Yaw 的 b0=182.5 虽来自扫频，但早期试写时触发过角速度保护**。当时还带着 TD 和不同输出上限，需在实机复核。
3. **没有烧录和带电试验**。首次上电建议先 `ENABLE=YAW`，从 2° 小阶跃开始。
4. 仿真摩擦、重力参数不是实测值，表中的绝对时间只能作趋势参考。
5. 静摩擦带来的静态误差需要实机确认：仿真里 Pitch 约 0.3°、Yaw 约 0.01°，实际值取决于 `Fs` 和 `wc`。若实测精度不够，先辨识摩擦再决定是否提高 `wc`。
6. 所有改动都在工作树中，尚未提交。

已完成：`HARDWARE_TUNING_GUIDE.md` 的旧 `YPARAM=r,...`、`YFF=0/1`、`YFFPARAM` 命令列表已清理，Pitch 试验步长和参数固化位置已同步为 `control_params.c`。

## 8. 实机验证顺序

1. 烧录后先 `STOP`，用 `GET` 确认 `yp=182.5,20,80,0.5`、`pp=278,12,48,0.5`。
2. `ENABLE=YAW`，做 2° 阶跃，确认残差 <0.1°、无明显振荡。
3. 做 30° 阶跃，确认超调 <5%、峰值电流 <1.5 A。
4. 匀速跟摇杆，确认 `STICKFF=1` 时跟随滞后接近 0；对比 `STICKFF=0`。
5. Yaw 稳定后再 `PITCH=1`，从行程中间位置做 2° 阶跃；确认不下坠、不来回振荡。
6. 最后才按 `tune_gimbal_yaw` / `tune_gimbal_pitch` 扫 `wc`，每次只改一档。

## 9. 回滚

本次没有执行 git 提交。需要回滚时可直接用 `git diff` 查看，或恢复工作树中的对应文件。