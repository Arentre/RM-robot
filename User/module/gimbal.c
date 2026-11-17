/*
 * 云台模组
 *
 * 控制链：CMD 指令 -> 目标姿态与摇杆速度前馈 -> 两轴 LADRC -> 归一化电流
 * 摩擦、重力和安装偏差由 LADRC 的扩张状态观测器统一估计，不再叠加外部前馈
 */

/* 头文件 */
#include "gimbal.h"
#include "component/joint_limit.h"

#include <math.h>
#include <string.h>

/* 私有变量 */
/* 私有函数 */

/**
 * @brief 由机体系角速度换算 ZYX 欧拉角速率，供两轴角度环使用
 *
 * @param[in,out] g 云台实例，调用方保证非空
 * @return 无返回值
 */
static void Gimbal_UpdateEulerRate(Gimbal_t *g)
{
    const float roll = g->feedback.eulr.imu.rol;
    const float pitch = g->feedback.eulr.imu.pit;
    const float p = g->feedback.gyro.x;
    const float q = g->feedback.gyro.y;
    const float r = g->feedback.gyro.z;
    const float cos_roll = cosf(roll);
    const float sin_roll = sinf(roll);
    const float cos_pitch = cosf(pitch);

    // 俯仰接近 90° 时欧拉角速率奇异，退化为机体系角速度，避免除零放大
    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(p) || !isfinite(q) ||
        !isfinite(r) || fabsf(cos_pitch) < 0.1f)
    {
        g->feedback.eulr_rate = g->feedback.gyro;
        return;
    }

    const float pitch_rate = cos_roll * q - sin_roll * r;
    const float yaw_rate = (sin_roll * q + cos_roll * r) / cos_pitch;
    g->feedback.eulr_rate.x = p + sinf(pitch) * yaw_rate;
    g->feedback.eulr_rate.y = pitch_rate;
    g->feedback.eulr_rate.z = yaw_rate;
}

/**
 * @brief 检查在线参数副本是否与控制器当前参数不同
 *
 * @param[in] ctrl 控制器实例，调用方保证非空
 * @param[in] param 在线参数副本，调用方保证非空
 * @return 任一参数变化时返回 1，否则返回 0
 */
static uint8_t Gimbal_LADRCParamChanged(const LADRC_t *ctrl,
                                        const volatile LADRC_Params_t *param)
{
    return ctrl->param.b0 != param->b0 || ctrl->param.wc != param->wc ||
           ctrl->param.w0 != param->w0 || ctrl->param.out_limit != param->out_limit;
}

/**
 * @brief 推进单轴 LADRC，参数变化或重新使能时先复位观测器
 *
 * @param[in,out] g 云台实例，调用方保证非空
 * @param[in] axis 轴索引，GIMBAL_ACTR_YAW_IDX 或 GIMBAL_ACTR_PIT_IDX
 * @param[in] enabled 该轴本拍允许输出
 * @param[in] reference 目标角度，单位 rad
 * @param[in] feedback 实测角度，单位 rad
 * @param[in] angular_speed 实测角速度，单位 rad/s
 * @param[in] reference_rate 摇杆角速度前馈，单位 rad/s，NAN 表示关闭
 * @param[in] previous_command 上一拍实际下发的归一化指令
 * @return 无返回值
 */
static void Gimbal_ControlAxis(Gimbal_t *g, uint8_t axis, uint8_t enabled,
                               float reference, float feedback, float angular_speed,
                               float reference_rate, float previous_command)
{
    LADRC_t *ctrl = &g->ladrc[axis];
    const volatile LADRC_Params_t *param = axis == GIMBAL_ACTR_YAW_IDX ?
        &gimbal_ladrc_yaw_param : &gimbal_ladrc_pit_param;

    // 轴被关闭时清零输出，下次使能重新按实测状态起控
    if (enabled == 0U)
    {
        g->ladrc_active[axis] = 0U;
        g->out[axis] = 0.0f;
        return;
    }

    // 首次运行或在线参数变化时重建增益，并从当前实测状态复位观测器
    if (g->ladrc_active[axis] == 0U || Gimbal_LADRCParamChanged(ctrl, param))
    {
        if (LADRC_Init(ctrl, param, g->sample_time) != 0)
        {
            g->ladrc_active[axis] = 0U;
            g->out[axis] = 0.0f;
            return;
        }
        LADRC_Reset(ctrl, feedback, angular_speed);
        g->ladrc_active[axis] = 1U;
    }

    // Yaw 使用单圈角度和最短路径误差，Pitch 使用带符号角度
    if (axis == GIMBAL_ACTR_YAW_IDX)
    {
        g->out[axis] = LADRC_UpdateAngle(ctrl, reference, feedback, angular_speed,
                                         reference_rate, previous_command);
    }
    else
    {
        g->out[axis] = LADRC_Update(ctrl, reference, feedback, angular_speed,
                                    reference_rate, previous_command);
    }
}

/**
 * @brief 切换云台模式并在进入角度模式时从当前姿态起控
 *
 * @param[in,out] g 云台实例，调用方保证非空
 * @param[in] mode 目标模式
 * @return 无返回值
 */
static void Gimbal_SetMode(Gimbal_t *g, CMD_GimbalMode_t mode)
{
    if (mode == g->mode)
    {
        return;
    }

    // 模式变化后两轴都需要重新初始化观测器，避免沿用上一个模式的输出历史
    for (uint8_t i = 0; i < GIMBAL_ACTR_NUM; i++)
    {
        g->ladrc_active[i] = 0U;
        g->out[i] = 0.0f;
    }

    // 进入角度模式时捕获当前姿态，避免追赶停机前的旧目标
    if (mode == GIMBAL_MODE_ABSOLUTE)
    {
        g->setpoint.eulr.yaw = g->yaw_control_feedback;
        g->setpoint.eulr.pit = g->feedback.eulr.imu.pit;
    }
    else if (g->mode == GIMBAL_MODE_RELAX && mode == GIMBAL_MODE_RELATIVE)
    {
        g->setpoint.eulr.yaw = g->feedback.eulr.encoder.yaw;
    }
    g->mode = mode;
}

/* 对外函数 */

int8_t Gimbal_Init(Gimbal_t *g, const Gimbal_Params_t *param, float target_freq)
{
    if (g == NULL || param == NULL || !isfinite(target_freq) || target_freq <= 0.0f)
    {
        return GIMBAL_ERR;
    }

    // 清空编码器辅助状态和观测器，默认保持卸力模式
    memset(g, 0, sizeof(*g));
    g->param = param;
    g->mode = GIMBAL_MODE_RELAX;
    g->sample_time = 1.0f / target_freq;
    g->last_wakeup_tick = osKernelGetTickCount();

    // 两轴参数在初始化时各校验一次，非法时由任务保持零输出
    if (LADRC_Init(&g->ladrc[GIMBAL_ACTR_YAW_IDX], &gimbal_ladrc_yaw_param,
                   g->sample_time) != 0 ||
        LADRC_Init(&g->ladrc[GIMBAL_ACTR_PIT_IDX], &gimbal_ladrc_pit_param,
                   g->sample_time) != 0)
    {
        return GIMBAL_ERR;
    }
    return GIMBAL_OK;
}

int8_t Gimbal_UpdateFeedback(Gimbal_t *gimbal, const CAN_t *can)
{
    if (gimbal == NULL || can == NULL)
    {
        return GIMBAL_ERR;
    }

    // 先保存本拍电机反馈，反装轴在这里统一翻到控制方向
    gimbal->feedback.eulr.encoder.yaw = can->motor.gimbal.named.yaw.rotor_angle;
    gimbal->feedback.motor.yaw_current = can->motor.gimbal.named.yaw.torque_current;
    gimbal->feedback.motor.pit_current = can->motor.gimbal.named.pit.torque_current;
    gimbal->feedback.motor.yaw_temp = can->motor.gimbal.named.yaw.temp;
    gimbal->feedback.motor.pit_temp = can->motor.gimbal.named.pit.temp;
    if (gimbal->param->reverse.yaw)
    {
        CircleReverse(&gimbal->feedback.eulr.encoder.yaw);
    }

    // 编码器每帧只展开一次，同一反馈重复到达时不再累计角度
    const uint8_t yaw = CAN_MOTOR_GIMBAL_YAW;
    gimbal->encoder_fresh = 0U;
    gimbal->encoder_delta = 0.0f;
    if (can->gimbal_feedback_count[yaw] == 0U ||
        can->gimbal_feedback_count[yaw] == gimbal->encoder_sample_count)
    {
        return GIMBAL_OK;
    }

    // 只有相邻采样间隔和当前数据龄期都在 20 ms 内才认为编码器可连续展开
    const uint32_t now = osKernelGetTickCount();
    const uint32_t max_gap = (20U * osKernelGetTickFreq() + 999U) / 1000U;
    AngleTrack_t *track = &gimbal->encoder_track;
    const uint32_t sample_tick = can->gimbal_feedback_tick[yaw];
    const uint8_t continuous_sample = track->ready != 0U &&
        (uint32_t)(sample_tick - track->sample_tick) <= max_gap &&
        (uint32_t)(now - sample_tick) <= max_gap;
    const float previous = track->continuous;
    AngleTrack_Update(track, gimbal->feedback.eulr.encoder.yaw, sample_tick, max_gap);
    if (continuous_sample != 0U)
    {
        gimbal->encoder_delta = track->continuous - previous;
        gimbal->encoder_fresh = 1U;
    }
    gimbal->encoder_sample_count = can->gimbal_feedback_count[yaw];
    return GIMBAL_OK;
}

int8_t Gimbal_Control(Gimbal_t *g, CMD_GimbalCmd_t *g_cmd, uint32_t now,
                      CAN_GimbalOutput_t previous_output)
{
    if (g == NULL || g_cmd == NULL)
    {
        return GIMBAL_ERR;
    }

    // 本拍周期只在这里计算一次，后续各阶段直接使用
    g->dt = (float)(now - g->last_wakeup_tick) / 1000.0f;
    g->last_wakeup_tick = now;
    const float assist_dt = g->dt > 0.0f && g->dt <= 0.02f ? g->dt : 0.002f;

    // Yaw 世界航向由 IMU 与编码器共同维持，底盘转动不能直接替换为编码器角
    Gimbal_UpdateEulerRate(g);
    const float yaw_continuous = AngleAssist_Update(
        &g->yaw_assist, g->feedback.eulr.imu.yaw, g->feedback.eulr_rate.z * assist_dt,
        g->encoder_delta, g->encoder_fresh);
    g->yaw_control_feedback = fmodf(yaw_continuous, M_2PI);
    if (g->yaw_control_feedback < 0.0f)
    {
        g->yaw_control_feedback += M_2PI;
    }

    // 记录起控瞬间：进入角度模式后的第一帧增量属于旧模式，丢弃并捕获当前位置
    const uint8_t entering_absolute =
        g->mode != GIMBAL_MODE_ABSOLUTE && g_cmd->mode == GIMBAL_MODE_ABSOLUTE;
    Gimbal_SetMode(g, g_cmd->mode);
    const uint8_t capture = entering_absolute && g_cmd->stick_rate_valid;
    const float delta_yaw = capture ? 0.0f : -g_cmd->delta_eulr.yaw;
    const float delta_pit = capture ? 0.0f : -g_cmd->delta_eulr.pit;

    // Yaw 目标按单圈角度累加，遥控正方向与云台坐标相反
    CircleAdd(&g->setpoint.eulr.yaw, delta_yaw, M_2PI);

    // Pitch 目标先累加再夹到软限位，反馈使用 IMU 带符号角
    const float requested_pitch = g->setpoint.eulr.pit + delta_pit;
    g->setpoint.eulr.pit = JointLimit_Target(
        requested_pitch, -GIMBAL_PITCH_SAFE_LIMIT_RAD, GIMBAL_PITCH_SAFE_LIMIT_RAD);
    g->pit_limit_active =
        fabsf(g->setpoint.eulr.pit - requested_pitch) > 0.00001f ||
        fabsf(g->feedback.eulr.imu.pit) >= GIMBAL_PITCH_SAFE_LIMIT_RAD;

    // 摇杆角速度与角度增量同向，作为微分项参考；关闭前馈时传 NAN
    const uint8_t use_stick_ff = gimbal_stick_ff_enable != 0U && g_cmd->stick_rate_valid;
    const float yaw_reference_rate =
        !use_stick_ff ? NAN : (capture ? 0.0f : -g_cmd->stick_rate_rad_s.yaw);
    float pit_reference_rate = NAN;
    if (use_stick_ff)
    {
        pit_reference_rate = capture ? 0.0f : -g_cmd->stick_rate_rad_s.pit;
        // 目标或反馈已在限位时禁止继续向外的速度前馈，保留向内动作
        pit_reference_rate = JointLimit_Output(g->setpoint.eulr.pit, pit_reference_rate,
                                               -GIMBAL_PITCH_SAFE_LIMIT_RAD,
                                               GIMBAL_PITCH_SAFE_LIMIT_RAD);
        pit_reference_rate = JointLimit_Output(g->feedback.eulr.imu.pit, pit_reference_rate,
                                               -GIMBAL_PITCH_SAFE_LIMIT_RAD,
                                               GIMBAL_PITCH_SAFE_LIMIT_RAD);
    }

    // 保存本拍参考角速度，供遥测和在线整定判断前馈是否生效
    g->reference_rate[GIMBAL_ACTR_YAW_IDX] = isfinite(yaw_reference_rate) ? yaw_reference_rate : 0.0f;
    g->reference_rate[GIMBAL_ACTR_PIT_IDX] = isfinite(pit_reference_rate) ? pit_reference_rate : 0.0f;

    // 增量只消费一次，防止重复累加
    AHRS_ResetEulr(&g_cmd->delta_eulr);

    // CAN 指令已按反装方向下发，观测器输入需要翻回控制方向
    const float previous_yaw = g->param->reverse.yaw ? -previous_output.named.yaw :
                                                       previous_output.named.yaw;
    const float previous_pit = g->param->reverse.pit ? -previous_output.named.pit :
                                                       previous_output.named.pit;

    // 只有角度模式闭环，其余模式统一清零输出并等待重新起控
    switch (g->mode)
    {
        case GIMBAL_MODE_ABSOLUTE:
            Gimbal_ControlAxis(g, GIMBAL_ACTR_YAW_IDX, gimbal_ladrc_yaw_enable,
                               g->setpoint.eulr.yaw, g->yaw_control_feedback,
                               g->feedback.eulr_rate.z, yaw_reference_rate, previous_yaw);
            Gimbal_ControlAxis(g, GIMBAL_ACTR_PIT_IDX, gimbal_ladrc_pit_enable,
                               g->setpoint.eulr.pit, g->feedback.eulr.imu.pit,
                               g->feedback.eulr_rate.y, pit_reference_rate, previous_pit);
            break;

        case GIMBAL_MODE_RELAX:
        case GIMBAL_MODE_RELATIVE:
        default:
            for (uint8_t i = 0; i < GIMBAL_ACTR_NUM; i++)
            {
                g->ladrc_active[i] = 0U;
                g->out[i] = 0.0f;
            }
            break;
    }

    // Pitch 机械限位只禁止继续向外运动；观测器下一拍使用限幅后的实际指令
    g->out[GIMBAL_ACTR_PIT_IDX] = JointLimit_Output(
        g->feedback.eulr.imu.pit, g->out[GIMBAL_ACTR_PIT_IDX],
        -GIMBAL_PITCH_SAFE_LIMIT_RAD, GIMBAL_PITCH_SAFE_LIMIT_RAD);

    // 控制量在控制方向计算，最后统一翻到电机安装方向
    if (g->param->reverse.yaw)
    {
        g->out[GIMBAL_ACTR_YAW_IDX] = -g->out[GIMBAL_ACTR_YAW_IDX];
    }
    if (g->param->reverse.pit)
    {
        g->out[GIMBAL_ACTR_PIT_IDX] = -g->out[GIMBAL_ACTR_PIT_IDX];
    }
    return GIMBAL_OK;
}

void Gimbal_DumpOutput(Gimbal_t *g, CAN_GimbalOutput_t *out)
{
    out->named.yaw = g->out[GIMBAL_ACTR_YAW_IDX];
    out->named.pit = g->out[GIMBAL_ACTR_PIT_IDX];
}