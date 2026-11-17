#include "module/control_params.h"

/* 集中维护 PID 和 LADRC 默认参数。 */

/* PID 的输出为归一化指令，电机转速单位为 RPM，角度单位为弧度。
 * Flash 可能选用英雄车配置，因此保留相应参数。 */
/* 依次为增益、比例、积分、微分、积分限幅、输出限幅、微分截止频率和回绕范围。 */
#define PID_PARAMS(k_, p_, i_, d_, integral_, output_, cutoff_, range_) \
  { .k = (k_), .p = (p_), .i = (i_), .d = (d_), .i_limit = (integral_), \
    .out_limit = (output_), .d_cutoff_freq = (cutoff_), .range = (range_) }

#define TUNE_CHASSIS_WHEEL PID_PARAMS(0.01f / CHASSIS_M3508_GEAR_RATIO, 1.0f, 0.0f, 0.0f, 20.0f, 4.0f / CAN_M3508_MAX_ABS_CUR, 20.0f, -1.0f)
#define TUNE_CHASSIS_FOLLOW PID_PARAMS(0.5f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, -1.0f, M_2PI)
#define TUNE_FRICTION_SPEED PID_PARAMS(0.001f, 1.0f, 0.2f, 0.01f, 0.5f, 0.5f, -1.0f, 0.0f)
#define TUNE_FEEDER_ANGLE PID_PARAMS(12.0f, 1.0f, 0.0f, 0.0450000018f, 1.0f, 1.0f, -1.0f, M_2PI)
#define TUNE_FEEDER_ANGLE_HERO PID_PARAMS(10.0f, 1.0f, 0.0f, 0.032f, 1.0f, 1.0f, -1.0f, M_2PI)

/* clang-format off */
#ifdef DEBUG
Config_RobotParam_t param_default = {
#else
static const Config_RobotParam_t param_default = {
#endif
  .model = ROBOT_MODEL_INFANTRY,

  .chassis = { /* 底盘模块参数 */
    .type = CHASSIS_TYPE_OMNI_CROSS,

    .motor_pid_param = TUNE_CHASSIS_WHEEL,

    .follow_pid_param = TUNE_CHASSIS_FOLLOW,

    .low_pass_cutoff_freq = {
      .in = 45.0f,
      .out = -1.0f,
    },

		.reverse = {
			.yaw = false,
		},

  }, /* 底盘参数 */

  .gimbal = { /* 云台模块参数 */
    .reverse = {
      .yaw = false,
      .pit = false,
    },
  }, /* 云台参数 */

  .shoot = { /* 射击模块参数 */

    .fric_pid_param = TUNE_FRICTION_SPEED,
    .trig_pid_param = TUNE_FEEDER_ANGLE,
    .low_pass_cutoff_freq = {
      .in = {
        .fric = -1.0f,
        .trig = -1.0f,
      },
      .out = {
        .fric = -1.0f,
        .trig = -1.0f,
      },
    },
    .num_trig_tooth = 10.0f,
    .trig_gear_ratio = 36.0f,
    .fric_radius = 0.03f,
    .cover_open_duty = 0.10f,
    .cover_close_duty = 0.050f,
    .model = SHOOT_MODEL_17MM,
    .bullet_speed = 25.f,
    .min_shoot_delay = (uint32_t)(1000.0f / 10.0f),
  }, /* 发射机构参数 */

  .can = {
    .chassis = BSP_CAN_1,
    .gimbal_yaw = BSP_CAN_1,
    .gimbal_pitch = BSP_CAN_2,
    .shoot = BSP_CAN_2,
    }, /* 总线配置 */
}; /* 默认机器人参数 */

static const Config_RobotParam_t param_hero = {
  .model = ROBOT_MODEL_HERO,

  .chassis = { /* 底盘模块参数 */
    .type = CHASSIS_TYPE_OMNI_CROSS,

    .motor_pid_param = TUNE_CHASSIS_WHEEL,

    .follow_pid_param = TUNE_CHASSIS_FOLLOW,

    .low_pass_cutoff_freq = {
      .in = 45.0f,
      .out = -1.0f,
    },

		.reverse = {
			.yaw = true,
		},
  }, /* 底盘参数 */

  .gimbal = { /* 云台模块参数 */
    .reverse = {
      .yaw = true,
      .pit = false,
    },
  }, /* 云台参数 */

  .shoot = { /* 射击模块参数 */

    .fric_pid_param = TUNE_FRICTION_SPEED,
    .trig_pid_param = TUNE_FEEDER_ANGLE_HERO,
    .low_pass_cutoff_freq = {
      .in = {
        .fric = -1.0f,
        .trig = -1.0f,
      },
      .out = {
        .fric = -1.0f,
        .trig = -1.0f,
      },
    },
    .num_trig_tooth = 6.0f,
    .trig_gear_ratio = 3591.0f / 187.0f,
    .fric_radius = 0.03f,
    .cover_open_duty = 0.125f,
    .cover_close_duty = 0.075f,
    .model = SHOOT_MODEL_42MM,
    .bullet_speed = 16.0f,
    .min_shoot_delay = (uint32_t)(1000.0f / 10.0f),
  }, /* 发射机构参数 */

  .can = {
    .chassis = BSP_CAN_1,
    .gimbal_yaw = BSP_CAN_1,
    .gimbal_pitch = BSP_CAN_2,
    .shoot = BSP_CAN_2,
    }, /* 总线配置 */
}; /* 英雄机器人参数 */

static const Config_PilotCfg_t cfg_qs = {
  .param = {
		.sens_mouse = 0.06f,
		.sens_rc = 6.0f,
    .map = {
      .key_map[CMD_BEHAVIOR_FORE] = {CMD_ACTIVE_PRESSED, CMD_KEY_W},
      .key_map[CMD_BEHAVIOR_BACK] = {CMD_ACTIVE_PRESSED, CMD_KEY_S},
      .key_map[CMD_BEHAVIOR_LEFT] = {CMD_ACTIVE_PRESSED, CMD_KEY_A},
      .key_map[CMD_BEHAVIOR_RIGHT] = {CMD_ACTIVE_PRESSED, CMD_KEY_D},
      .key_map[CMD_BEHAVIOR_ACCELERATE] = {CMD_ACTIVE_PRESSED, CMD_KEY_SHIFT},
      .key_map[CMD_BEHAVIOR_DECELEBRATE] = {CMD_ACTIVE_PRESSED, CMD_KEY_CTRL},
      .key_map[CMD_BEHAVIOR_FIRE] = {CMD_ACTIVE_PRESSED, CMD_L_CLICK},
      .key_map[CMD_BEHAVIOR_FIRE_MODE] = {CMD_ACTIVE_PRESSING, CMD_R_CLICK},
      .key_map[CMD_BEHAVIOR_FOLLOWGIMBAL35] = {CMD_ACTIVE_PRESSING, CMD_KEY_E},
      .key_map[CMD_BEHAVIOR_OPENCOVER] =  {CMD_ACTIVE_PRESSING, CMD_KEY_F},
      .key_map[CMD_BEHAVIOR_REVTRIG] = {CMD_ACTIVE_PRESSING, CMD_KEY_R},
      .key_map[CMD_BEHAVIOR_ROTOR] = {CMD_ACTIVE_PRESSING, CMD_KEY_G},
    },
    .move = {
      .move_sense = 1.6f,
      .move_fast_sense = 2.4f,
      .move_slow_sense = 0.8f,
    },
    .screen = {
      .height = 1080,
      .width = 1920,
    },
  },
};

static const Config_PilotCfg_t cfg_zyma = {
  .param = {
		.sens_mouse = 0.06f,
		.sens_rc = 6.0f,
    .map = {
      .key_map[CMD_BEHAVIOR_FORE] = {CMD_ACTIVE_PRESSED, CMD_KEY_W},
      .key_map[CMD_BEHAVIOR_BACK] = {CMD_ACTIVE_PRESSED, CMD_KEY_S},
      .key_map[CMD_BEHAVIOR_LEFT] = {CMD_ACTIVE_PRESSED, CMD_KEY_A},
      .key_map[CMD_BEHAVIOR_RIGHT] = {CMD_ACTIVE_PRESSED, CMD_KEY_D},
      .key_map[CMD_BEHAVIOR_ACCELERATE] = {CMD_ACTIVE_PRESSED, CMD_KEY_SHIFT},
      .key_map[CMD_BEHAVIOR_DECELEBRATE] = {CMD_ACTIVE_PRESSED, CMD_KEY_CTRL},
      .key_map[CMD_BEHAVIOR_FIRE] = {CMD_ACTIVE_PRESSED, CMD_L_CLICK},
      .key_map[CMD_BEHAVIOR_FIRE_MODE] = {CMD_ACTIVE_PRESSING, CMD_R_CLICK},
      .key_map[CMD_BEHAVIOR_FOLLOWGIMBAL35] = {CMD_ACTIVE_PRESSING, CMD_KEY_E},
      .key_map[CMD_BEHAVIOR_OPENCOVER] =  {CMD_ACTIVE_PRESSING, CMD_KEY_F},
      .key_map[CMD_BEHAVIOR_REVTRIG] = {CMD_ACTIVE_PRESSING, CMD_KEY_R},
      .key_map[CMD_BEHAVIOR_ROTOR] = {CMD_ACTIVE_PRESSING, CMD_KEY_G},
    },
    .move = {
      .move_sense = 1.6f,
      .move_fast_sense = 2.4f,
      .move_slow_sense = 1.6f,
    },
  },
};

/* clang-format on */

const Config_RobotParamMap_t robot_param_map[] = {
    {"default", &param_default},
    {"infantry", &param_default},
    {"hero", &param_hero},
    {NULL, NULL},
};

const Config_PilotCfgMap_t pilot_cfg_map[] = {
    {"qs", &cfg_qs},
    {"zyma", &cfg_zyma},
    {NULL, NULL},
};

/* 两轴默认使能；关闭对应轴后该轴保持零输出，便于单轴台架试验。 */
volatile uint8_t gimbal_ladrc_yaw_enable = 1U;
volatile uint8_t gimbal_ladrc_pit_enable = 1U;
/* 摇杆角速度作为微分项参考，默认启用；关闭后按零前馈处理。 */
volatile uint8_t gimbal_stick_ff_enable = 1U;

/*
 * 二阶 LADRC 默认参数：
 * - Yaw 的 b0=182.5 来自上下扫频辨识，对应转动惯量约 0.0122 kg·m²
 * - Pitch 的 b0=278 由 0.008 kg·m² 估算，装车后必须用 identify_gimbal_physical 重测
 * - wc 为控制器带宽，w0 取 4 倍 wc；500 Hz 下 w0*T=0.16，满足离散稳定性
 * - out_limit=0.5 约对应 1.5 A；1.0 为 GM6020 峰值 3 A，只允许短时使用
 */
volatile LADRC_Params_t gimbal_ladrc_yaw_param = {
    .b0 = 182.5f, .wc = 20.0f, .w0 = 80.0f, .out_limit = 0.5f};
volatile LADRC_Params_t gimbal_ladrc_pit_param = {
    .b0 = 278.0f, .wc = 12.0f, .w0 = 48.0f, .out_limit = 0.5f};

/* BMI088 加热控制参数。 */
const KPID_Params_t imu_temp_ctrl_pid_param = {
    .k = 0.15f,
    .p = 1.0f,
    .i = 0.0f,
    .d = 0.0f,
    .i_limit = 1.0f,
    .out_limit = 1.0f,
};

