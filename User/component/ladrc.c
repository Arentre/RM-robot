#include "ladrc.h"
#include "angle_track.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/**
 * @brief 把输出限制在对称区间内
 *
 * @param[in] value 待限幅的值
 * @param[in] limit 绝对值上限，调用方保证为正数
 * @return 限幅后的值
 */
static float LADRC_Clamp(float value, float limit)
{
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

/**
 * @brief 执行一拍观测器和状态误差反馈
 *
 * @param[in,out] ctrl 控制器实例，调用方保证非空
 * @param[in] error 角度误差，单位 rad，已由调用方处理环绕
 * @param[in] feedback 连续角度反馈，单位 rad
 * @param[in] angular_speed 实测角速度，单位 rad/s
 * @param[in] reference_rate 目标角速度前馈，单位 rad/s
 * @param[in] previous_command 上一拍实际下发的归一化指令
 * @return 限幅后的归一化电机指令
 */
static float LADRC_Step(LADRC_t *ctrl, float error, float feedback, float angular_speed,
                        float reference_rate, float previous_command)
{
    // 陀螺仪缺失时保留观测器速度估计，参考角速度缺失时按零前馈处理
    const float control_rate = isfinite(reference_rate) ? reference_rate : 0.0f;
    const float rate_feedback = isfinite(angular_speed) ? angular_speed : ctrl->z2;

    // 三阶 LESO：梯形积分，输入是上一拍真正下发到电机的总指令
    const float e = ctrl->z1 - feedback;
    const float dz3 = -ctrl->beta3 * e;
    const float dz2 = ctrl->z3 - ctrl->beta2 * e + ctrl->param.b0 * previous_command;
    const float dz1 = ctrl->z2 - ctrl->beta1 * e;
    ctrl->z3 += ctrl->half_T * (dz3 + ctrl->z3_i);
    ctrl->z2 += ctrl->half_T * (dz2 + ctrl->z2_i);
    ctrl->z1 += ctrl->half_T * (dz1 + ctrl->z1_i);
    ctrl->z3_i = dz3;
    ctrl->z2_i = dz2;
    ctrl->z1_i = dz1;

    // LSEF：位置和速度都使用实测反馈，z3 抵消摩擦、重力和参数失配
    const float u0 = ctrl->kp * error + ctrl->kd * (control_rate - rate_feedback);
    const float output = (u0 - ctrl->z3) / ctrl->param.b0;

    // 计算链出口检查一次，非有限结果按观测器复位后的零输出处理
    if (!isfinite(output) || !isfinite(ctrl->z1) || !isfinite(ctrl->z2) || !isfinite(ctrl->z3))
    {
        LADRC_Reset(ctrl, feedback, 0.0f);
        return 0.0f;
    }
    ctrl->output = LADRC_Clamp(output, ctrl->param.out_limit);
    return ctrl->output;
}

int LADRC_Init(LADRC_t *ctrl, const volatile LADRC_Params_t *param, float T)
{
    // 先复制在线参数，再在信任边界集中检查一次
    const LADRC_Params_t p = {
        .b0 = param->b0,
        .wc = param->wc,
        .w0 = param->w0,
        .out_limit = param->out_limit,
    };
    if (ctrl == NULL || param == NULL || !isfinite(T) || T <= 0.0f || !isfinite(p.b0) ||
        fabsf(p.b0) < 1.0e-6f || !isfinite(p.wc) || p.wc <= 0.0f || !isfinite(p.w0) ||
        p.w0 <= 0.0f || !isfinite(p.out_limit) || p.out_limit <= 0.0f)
    {
        return -1;
    }

    // 观测器按三重极点 -w0 配置，反馈按临界阻尼二阶系统配置
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->param = p;
    ctrl->T = T;
    ctrl->half_T = 0.5f * T;
    ctrl->beta1 = 3.0f * p.w0;
    ctrl->beta2 = 3.0f * p.w0 * p.w0;
    ctrl->beta3 = p.w0 * p.w0 * p.w0;
    ctrl->kp = p.wc * p.wc;
    ctrl->kd = 2.0f * p.wc;
    return 0;
}

void LADRC_Reset(LADRC_t *ctrl, float angle, float angular_speed)
{
    // 复位后观测器与实测状态一致，扰动估计从零开始
    ctrl->z1 = angle;
    ctrl->z2 = angular_speed;
    ctrl->z3 = 0.0f;
    ctrl->z1_i = 0.0f;
    ctrl->z2_i = 0.0f;
    ctrl->z3_i = 0.0f;
    ctrl->output = 0.0f;
}

float LADRC_Update(LADRC_t *ctrl, float reference, float feedback, float angular_speed,
                   float reference_rate, float previous_command)
{
    // 外部角度和角速度来自 IMU，非法帧不进入观测器
    if (ctrl == NULL || !isfinite(reference) || !isfinite(feedback))
    {
        return 0.0f;
    }
    return LADRC_Step(ctrl, reference - feedback, feedback, angular_speed, reference_rate,
                      previous_command);
}

float LADRC_UpdateAngle(LADRC_t *ctrl, float reference, float feedback, float angular_speed,
                        float reference_rate, float previous_command)
{
    if (ctrl == NULL || !isfinite(reference) || !isfinite(feedback))
    {
        return 0.0f;
    }

    // 观测器位置状态周期性地平移回单圈区间，连续转动时只保留一个周期内的偏差
    if (fabsf(ctrl->z1) >= ANGLE_TRACK_TAU)
    {
        const float offset = truncf(ctrl->z1 / ANGLE_TRACK_TAU) * ANGLE_TRACK_TAU;
        ctrl->z1 -= offset;
    }

    // 反馈取相对 z1 的连续角，目标取相对实测角的最短路径误差
    const float continuous_feedback = ctrl->z1 + AngleTrack_Error(feedback, ctrl->z1);
    const float error = AngleTrack_Error(reference, feedback);
    return LADRC_Step(ctrl, error, continuous_feedback, angular_speed, reference_rate,
                      previous_command);
}