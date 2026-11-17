/*
 * 二阶线性自抗扰控制器
 *
 * 被控对象按“双积分 + 总扰动”建模，u 为归一化电机指令：
 *   dω/dt = b0 * u + f
 * 其中 f 包含黏性摩擦、静摩擦、重力矩、外部扰动以及 b0 失配
 *
 * 控制器由三阶线性扩张状态观测器 LESO 和 PD 型线性状态误差反馈 LSEF 组成：
 *   z1' = z2 - β1 * e
 *   z2' = z3 - β2 * e + b0 * u
 *   z3' = -β3 * e
 *   u0  = kp * (reference - feedback) + kd * (reference_rate - feedback_rate)
 *   u   = (u0 - z3) / b0
 *
 * 位置和速度反馈都使用实测值，z1、z2 只在观测器内部参与扰动估计
 * 控制律直接使用实测角，避免观测器位置状态在闭环中引入额外相位滞后
 * 参考角速度用于摇杆前馈，调用方传入 NAN 时按零处理
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/*
 * LADRC 参数：
 * - b0：归一化指令到角加速度的估计增益，单位 rad/s²/单位指令，符号由控制方向决定
 * - wc：控制器带宽，单位 rad/s，决定 kp = wc² 和 kd = 2 * wc
 * - w0：扩张状态观测器带宽，单位 rad/s，建议取 3~5 倍 wc
 * - out_limit：归一化指令的绝对值上限，1.0 对应 GM6020 的 3 A
 */
typedef struct
{
    float b0;
    float wc;
    float w0;
    float out_limit;
} LADRC_Params_t;

/*
 * 控制器运行状态：
 * - T、half_T：控制周期和半个控制周期，单位 s
 * - beta1~beta3：观测器增益，按三重极点 -w0 配置
 * - kp、kd：状态误差反馈增益，kp = wc²、kd = 2 * wc
 * - z1~z3：观测器的角度、角速度和总扰动估计
 * - z1_i~z3_i：上一拍导数，用于梯形积分
 * - output：限幅后的控制输出，也是下一拍观测器的输入
 */
typedef struct
{
    LADRC_Params_t param;
    float T;
    float half_T;
    float beta1;
    float beta2;
    float beta3;
    float kp;
    float kd;
    float z1;
    float z2;
    float z3;
    float z1_i;
    float z2_i;
    float z3_i;
    float output;
} LADRC_t;

/**
 * @brief 初始化控制器并从参数副本计算观测器和反馈增益
 *
 * @param[in,out] ctrl 控制器实例，调用方保证非空
 * @param[in] param 在线可写的参数副本，调用方保证非空且数值合法；本函数仍按信任边界检查
 * @param[in] T 控制周期，单位 s，必须为有限正数
 * @return 参数合法返回 0，否则返回 -1
 */
int LADRC_Init(LADRC_t *ctrl, const volatile LADRC_Params_t *param, float T);

/**
 * @brief 用当前实测状态复位观测器和输出，用于起控、模式切换和数值异常恢复
 *
 * @param[in,out] ctrl 控制器实例，调用方保证非空
 * @param[in] angle 当前角度，单位 rad
 * @param[in] angular_speed 当前角速度，单位 rad/s
 * @return 无返回值
 */
void LADRC_Reset(LADRC_t *ctrl, float angle, float angular_speed);

/**
 * @brief 执行一拍不环绕角度的 LADRC 计算，用于 Pitch 轴
 *
 * @param[in,out] ctrl 控制器实例，调用方保证非空且已初始化
 * @param[in] reference 目标角度，单位 rad
 * @param[in] feedback 实测角度，单位 rad
 * @param[in] angular_speed 实测角速度，单位 rad/s，非有限时回退到观测器速度状态
 * @param[in] reference_rate 目标角速度前馈，单位 rad/s，NAN 表示不启用前馈
 * @param[in] previous_command 上一拍实际下发到电机的归一化指令，调用方保证有限
 * @return 限幅后的归一化电机指令
 */
float LADRC_Update(LADRC_t *ctrl, float reference, float feedback,
                   float angular_speed, float reference_rate,
                   float previous_command);

/**
 * @brief 执行一拍循环角度的 LADRC 计算，用于 Yaw 轴
 *
 * 目标和反馈都按单圈角度传入，内部取最短路径误差，并周期性地把观测器位置状态
 * 平移到单圈区间，保证连续转动时 z1 不会持续增大
 *
 * @param[in,out] ctrl 控制器实例，调用方保证非空且已初始化
 * @param[in] reference 目标角度，单位 rad，范围 [0, 2π)
 * @param[in] feedback 实测角度，单位 rad，范围 [0, 2π)
 * @param[in] angular_speed 实测角速度，单位 rad/s
 * @param[in] reference_rate 目标角速度前馈，单位 rad/s，NAN 表示不启用前馈
 * @param[in] previous_command 上一拍实际下发到电机的归一化指令
 * @return 限幅后的归一化电机指令
 */
float LADRC_UpdateAngle(LADRC_t *ctrl, float reference, float feedback,
                        float angular_speed, float reference_rate,
                        float previous_command);

#ifdef __cplusplus
}
#endif