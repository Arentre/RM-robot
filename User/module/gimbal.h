/*
 * 云台模组
 *
 * 两轴均为“角度指令 -> 二阶 LADRC -> 归一化电流指令”的单环结构
 * 摩擦、重力和参数失配由扩张状态观测器估计，不再叠加外部前馈
 */

#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

/* 头文件 */
#include "component/ahrs.h"
#include "component/angle_track.h"
#include "component/cmd.h"
#include "component/ladrc.h"
#include "device/can.h"

/* 对外常量 */
#define GIMBAL_OK (0)        /* 运行正常 */
#define GIMBAL_ERR (-1)      /* 运行时发现了其他错误 */
#define GIMBAL_ERR_NULL (-2) /* 运行时发现NULL指针 */
#define GIMBAL_ERR_MODE (-3) /* 运行时配置了错误的CMD_GimbalMode_t */

/* Pitch 姿态范围和机体系角速度保护 */
#define GIMBAL_PITCH_SAFE_LIMIT_RAD (1.22173048f)  /* 70° 软目标限位 */
#define GIMBAL_GYRO_SAFE_NORM_RAD_S (12.21730476f) /* 机体系角速度模长 700°/s */
#define GIMBAL_NORMALIZED_OUTPUT_MAX (1.0f)        /* CAN 归一化指令范围 */

/* 用enum组合所有执行器，GIMBAL_ACTR_NUM长度的数组都可以用这个枚举访问 */
enum Gimbal_Actuator_e
{
    GIMBAL_ACTR_YAW_IDX = 0, /* Yaw轴控制相关的索引值 */
    GIMBAL_ACTR_PIT_IDX,     /* Pitch轴控制相关的索引值 */
    GIMBAL_ACTR_NUM,         /* 总共的动作器数量 */
};

/* 台架保护停机原因，保留旧诊断码以兼容上位机 */
typedef enum
{
    GIMBAL_TEST_STOP_NONE = 0,
    GIMBAL_TEST_STOP_COMMAND = 1,
    GIMBAL_TEST_STOP_TIMEOUT = 2,              /* 串口轨迹超时 */
    GIMBAL_TEST_STOP_YAW_TRAVEL = 3,           /* 保留旧诊断码，不据此限制行程 */
    GIMBAL_TEST_STOP_RATE = 4,                 /* 机体系陀螺仪角速度模长超限 */
    GIMBAL_TEST_STOP_INVALID_FEEDBACK = 5,
    GIMBAL_TEST_STOP_PITCH_PROTECT = 6,        /* 旧 Pitch 越界诊断码 */
    GIMBAL_TEST_STOP_PITCH_TRAVEL = 7,         /* 保留旧诊断码，不据此限制行程 */
    GIMBAL_TEST_STOP_INVALID_TARGET = 8,
    GIMBAL_TEST_STOP_CAN_TX = 9,
    GIMBAL_TEST_STOP_ACTUATOR_CURRENT = 10,    /* 反馈电流持续超限 */
    GIMBAL_TEST_STOP_CAN_RX = 11,
    GIMBAL_TEST_STOP_IMU_TIMEOUT = 12,
    GIMBAL_TEST_STOP_FEEDBACK_JUMP = 13,
    GIMBAL_TEST_STOP_INVALID_OUTPUT = 14,
    GIMBAL_TEST_STOP_REMOTE_TIMEOUT = 15,
    GIMBAL_TEST_STOP_CONTROL_TIMEOUT = 16,
    GIMBAL_TEST_STOP_CAN_BUS_OFF = 17,
} Gimbal_TestStopReason_e;

/*
 * 供 Keil Watch 查看的在线保护状态
 * 上次故障原因在解除后再使能时仍保留
 */
typedef struct
{
    uint32_t last_reason;
    uint32_t trip_count;
    uint32_t fault_latched;
    uint32_t tx_age_ms;
    uint32_t feedback_age_ms[GIMBAL_ACTR_NUM];
    uint32_t feedback_count[GIMBAL_ACTR_NUM];
    uint32_t rx_queue_drop_count;
    uint32_t imu_age_ms;
    uint32_t accl_age_ms;
} GimbalProtectionStatus_t;

extern volatile GimbalProtectionStatus_t gimbal_protection_status;

/*
 * 输出清零之前保存的快照，仅新保护触发时更新
 * 解除、再使能和实时遥测均不清除快照
 */
typedef struct
{
    uint32_t reason;
    uint32_t tick;
    GimbalProtectionStatus_t link;
    uint32_t can_esr;
    uint32_t can_tsr;
    uint32_t output_age_ms;
    uint32_t imu_io_error_count;
    uint32_t invalid_feedback_count[GIMBAL_ACTR_NUM];
    uint32_t invalid_output_count;
    uint32_t pitch_control_enabled;
    uint32_t serial_control_active;
    uint32_t mismatch_count[GIMBAL_ACTR_NUM];
    AHRS_Eulr_t attitude;
    AHRS_Gyro_t gyro;
    float previous_pitch;
    float pitch_target;
    float output[GIMBAL_ACTR_NUM];
    float current[GIMBAL_ACTR_NUM];
    float temperature[GIMBAL_ACTR_NUM];
} GimbalFaultSnapshot_t;

extern volatile GimbalFaultSnapshot_t gimbal_fault_snapshot;

/*
 * 云台初始化参数
 * reverse 表示电机安装方向，控制内部统一按角度增大方向为正
 */
typedef struct
{
    struct
    {
        bool yaw;
        bool pit;
    } reverse;
} Gimbal_Params_t;

/* 云台反馈数据，包含控制使用的姿态、角速度和电机状态 */
typedef struct
{
    AHRS_Accl_t accl; /* BMI088 原始加速度，单位为 g */
    AHRS_Gyro_t gyro; /* IMU 机体系角速度，单位 rad/s */
    AHRS_Gyro_t eulr_rate; /* 由机体系角速度换算的 ZYX 欧拉角速率，单位 rad/s */

    struct
    {
        float yaw_current; /* GM6020 转矩电流反馈，单位 A */
        float pit_current;
        float yaw_temp; /* 温度，单位摄氏度 */
        float pit_temp;
    } motor;

    struct
    {
        AHRS_Eulr_t imu;     /* 由 IMU 计算的欧拉角 */
        AHRS_Eulr_t encoder; /* 仅使用 Yaw 编码器角 */
    } eulr;
} Gimbal_Feedback_t;

/*
 * 云台运行主结构体
 * 保存初始化参数、控制中间状态、观测器和输出
 */
typedef struct
{
    uint32_t last_wakeup_tick; /* 上一拍控制时刻，单位 ms */
    float dt;                  /* 本拍控制周期，单位 s */
    float sample_time;         /* 标称控制周期，单位 s */

    const Gimbal_Params_t *param; /* 云台参数，由 Gimbal_Init 设定 */
    CMD_GimbalMode_t mode;        /* 云台模式 */

    struct
    {
        AHRS_Eulr_t eulr; /* 云台目标姿态，单位 rad */
    } setpoint;

    LADRC_t ladrc[GIMBAL_ACTR_NUM];    /* 两轴二阶 LADRC */
    uint8_t ladrc_active[GIMBAL_ACTR_NUM]; /* 观测器已按当前参数初始化 */
    uint8_t pit_limit_active;              /* Pitch 目标或反馈到达软限位 */
    float reference_rate[GIMBAL_ACTR_NUM]; /* 本拍微分项参考角速度，单位 rad/s */

    float out[GIMBAL_ACTR_NUM]; /* 归一化输出，电机方向 */

    Gimbal_Feedback_t feedback; /* 控制反馈 */

    // 电机关节位置使用连续弧度，不代表世界坐标下的姿态
    AngleTrack_t encoder_track;
    uint32_t encoder_sample_count;
    float encoder_delta;
    uint8_t encoder_fresh;
    AngleAssist_t yaw_assist;
    float yaw_control_feedback;
} Gimbal_t;

/* 运行期可写的轴使能和前馈开关，供 Keil Watch 和串口调参使用 */
extern volatile uint8_t gimbal_ladrc_yaw_enable;
extern volatile uint8_t gimbal_ladrc_pit_enable;
extern volatile uint8_t gimbal_stick_ff_enable;
/* 统计连续反馈过流的周期数 */
extern volatile uint16_t gimbal_actuator_mismatch_count[GIMBAL_ACTR_NUM];
extern volatile LADRC_Params_t gimbal_ladrc_yaw_param;
extern volatile LADRC_Params_t gimbal_ladrc_pit_param;

/* 对外函数声明 */

/**
 * @brief 初始化云台并校验两轴 LADRC 参数
 *
 * @param[in,out] g 云台实例，调用方保证非空
 * @param[in] param 云台参数，调用方保证非空
 * @param[in] target_freq 控制任务标称频率，单位 Hz
 * @return 成功返回 0，参数非法返回 GIMBAL_ERR
 */
int8_t Gimbal_Init(Gimbal_t *g, const Gimbal_Params_t *param, float target_freq);

/**
 * @brief 通过 CAN 反馈更新云台电机状态和 Yaw 连续编码器角
 *
 * @param[in,out] gimbal 云台实例，调用方保证非空
 * @param[in] can CAN 设备反馈快照，调用方保证非空
 * @return 成功返回 0，参数为空返回 GIMBAL_ERR
 */
int8_t Gimbal_UpdateFeedback(Gimbal_t *gimbal, const CAN_t *can);

/**
 * @brief 运行一拍云台控制，更新两轴归一化输出
 *
 * @param[in,out] g 云台实例，调用方保证非空
 * @param[in,out] g_cmd 云台指令，增量在函数内消费并清零
 * @param[in] now 当前控制时刻，单位 ms
 * @param[in] previous_output 每轴最近成功入 CAN 发送邮箱的指令，使用电机方向
 * @return 成功返回 0，参数为空返回 GIMBAL_ERR
 */
int8_t Gimbal_Control(Gimbal_t *g, CMD_GimbalCmd_t *g_cmd, uint32_t now,
                      CAN_GimbalOutput_t previous_output);

/**
 * @brief 复制两轴归一化输出到 CAN 设备结构
 *
 * @param[in] g 云台实例，调用方保证非空
 * @param[out] out CAN 云台输出，调用方保证非空
 * @return 无返回值
 */
void Gimbal_DumpOutput(Gimbal_t *g, CAN_GimbalOutput_t *out);

#ifdef __cplusplus
}
#endif