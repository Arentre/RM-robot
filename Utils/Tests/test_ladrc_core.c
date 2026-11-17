/*
 * LADRC 核心行为主机测试
 *
 * 对象按双积分建模：dω/dt = b0 * u + f
 * 覆盖阶跃响应、常值扰动抑制、角度环绕和摇杆速度前馈
 */

#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "ladrc.h"

#define DT (0.002f)
#define B0 (182.5f)

static LADRC_Params_t make_params(float out_limit)
{
    const LADRC_Params_t p = {.b0 = B0, .wc = 20.0f, .w0 = 80.0f, .out_limit = out_limit};
    return p;
}

/* 半隐式欧拉推进无摩擦双积分对象 */
static void plant_step(float *angle, float *rate, float command, float disturbance)
{
    *rate += DT * (B0 * command + disturbance);
    *angle += DT * (*rate);
}

static void check_step_response(void)
{
    const LADRC_Params_t p = make_params(1.0f);
    LADRC_t ctrl;
    assert(LADRC_Init(&ctrl, &p, DT) == 0);
    LADRC_Reset(&ctrl, 0.0f, 0.0f);

    const float reference = 0.5f;
    float angle = 0.0f;
    float rate = 0.0f;
    float peak = 0.0f;
    for (int i = 0; i < 1000; i++)
    {
        const float command = LADRC_Update(&ctrl, reference, angle, rate, NAN, ctrl.output);
        plant_step(&angle, &rate, command, 0.0f);
        if (angle > peak)
        {
            peak = angle;
        }
    }

    // 临界阻尼响应不应超调，1.5 s 后应稳定在 2% 以内
    assert(peak <= reference * 1.01f);
    assert(fabsf(angle - reference) <= 0.02f * reference);
}

static void check_disturbance_rejection(void)
{
    const LADRC_Params_t p = make_params(1.0f);
    LADRC_t ctrl;
    assert(LADRC_Init(&ctrl, &p, DT) == 0);
    LADRC_Reset(&ctrl, 0.0f, 0.0f);

    // 20 rad/s² 常值扰动约等于 0.11 归一化指令，观测器应收敛并抵消它
    const float disturbance = 20.0f;
    float angle = 0.0f;
    float rate = 0.0f;
    for (int i = 0; i < 1500; i++)
    {
        const float command = LADRC_Update(&ctrl, 0.0f, angle, rate, NAN, ctrl.output);
        plant_step(&angle, &rate, command, disturbance);
    }
    assert(fabsf(angle) < 0.01f);
    // z3 的单位是角加速度，稳态时应等于外加扰动
    assert(fabsf(ctrl.z3 - disturbance) < 2.0f);
}

static void check_angle_wrap(void)
{
    const LADRC_Params_t p = make_params(1.0f);
    LADRC_t reference_ctrl;
    LADRC_t offset_ctrl;
    assert(LADRC_Init(&reference_ctrl, &p, DT) == 0);
    assert(LADRC_Init(&offset_ctrl, &p, DT) == 0);
    LADRC_Reset(&reference_ctrl, 0.4f, 0.2f);
    LADRC_Reset(&offset_ctrl, 0.4f, 0.2f);

    // 观测器位置状态多出整数圈时，输出必须与基准完全一致
    const LADRC_t initial = reference_ctrl;
    for (int turn = -100; turn <= 100; turn++)
    {
        reference_ctrl = initial;
        LADRC_t ctrl = initial;
        ctrl.z1 += (float)turn * 6.28318530717958647692f;
        const float expected = LADRC_UpdateAngle(&reference_ctrl, 0.5f, 0.4f, 0.2f, 0.12f, 0.0f);
        const float actual = LADRC_UpdateAngle(&ctrl, 0.5f, 0.4f, 0.2f, 0.12f, 0.0f);
        assert(fabsf(actual - expected) < 0.001f);
        assert(fabsf(ctrl.z1) < 6.28318530717958647692f + 0.1f);
    }
}

static void check_rate_feedforward(void)
{
    const LADRC_Params_t p = make_params(1.0f);
    LADRC_t ctrl;
    assert(LADRC_Init(&ctrl, &p, DT) == 0);
    LADRC_Reset(&ctrl, 0.0f, 0.0f);

    // 匀速目标配合摇杆速度前馈时，稳态误差应接近零
    const float velocity = 1.0f;
    float angle = 0.0f;
    float rate = 0.0f;
    for (int i = 0; i < 750; i++)
    {
        const float reference = velocity * (float)i * DT;
        const float command = LADRC_Update(&ctrl, reference, angle, rate, velocity, ctrl.output);
        plant_step(&angle, &rate, command, 0.0f);
    }
    assert(fabsf(angle - velocity * 749.0f * DT) < 0.01f);
}

static void check_invalid_params(void)
{
    LADRC_t ctrl;
    const LADRC_Params_t zero_b0 = {.b0 = 0.0f, .wc = 20.0f, .w0 = 80.0f, .out_limit = 1.0f};
    const LADRC_Params_t zero_wc = {.b0 = B0, .wc = 0.0f, .w0 = 80.0f, .out_limit = 1.0f};
    const LADRC_Params_t zero_w0 = {.b0 = B0, .wc = 20.0f, .w0 = 0.0f, .out_limit = 1.0f};
    const LADRC_Params_t zero_limit = {.b0 = B0, .wc = 20.0f, .w0 = 80.0f, .out_limit = 0.0f};
    assert(LADRC_Init(&ctrl, &zero_b0, DT) != 0);
    assert(LADRC_Init(&ctrl, &zero_wc, DT) != 0);
    assert(LADRC_Init(&ctrl, &zero_w0, DT) != 0);
    assert(LADRC_Init(&ctrl, &zero_limit, DT) != 0);
    assert(LADRC_Init(&ctrl, &zero_b0, 0.0f) != 0);
}

int main(void)
{
    check_step_response();
    check_disturbance_rejection();
    check_angle_wrap();
    check_rate_feedforward();
    check_invalid_params();
    puts("LADRC core tests passed");
    return 0;
}