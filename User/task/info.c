/* 通过 USB 输出 VOFA+ FireWater 遥测并处理调参命令。 */

/* 头文件 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/usb.h"
#include "component/crc16.h"
#include "module/gimbal.h"
#include "task/user_task.h"

/* 私有类型 */
/* 私有常量 */
/* 私有宏 */
/* 私有变量 */
extern Gimbal_t gimbal;
extern volatile float gimbal_yaw_test_origin_rad;
extern volatile float gimbal_pit_test_origin_rad;
extern volatile uint8_t gimbal_test_stop_reason;
extern volatile uint8_t gimbal_yaw_chirp_active;
extern volatile uint8_t gimbal_yaw_chirp_down;
extern volatile uint32_t gimbal_yaw_chirp_start_tick;
volatile GimbalTargetInput_t gimbal_target_input = {0};

/* 与 sp_vision_25 的 VisionToGimbal 二进制布局一致，共 29 字节。 */
typedef struct __attribute__((packed)) {
  uint8_t head[2];
  uint8_t mode;
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  uint16_t crc16;
} VisionToGimbalPacket_t;
typedef char VisionToGimbalPacketSizeCheck[
    sizeof(VisionToGimbalPacket_t) == 29U ? 1 : -1];

static void Gimbal_SerialStop(uint8_t reason);

/* 调用方必须持有内核锁，最后更新版本号以提交目标。 */
static void Gimbal_TargetCommitLocked(void) {
  gimbal_target_input.update_tick = osKernelGetTickCount();
  gimbal_target_input.revision++;
}

static void Gimbal_TargetClearTrajectoryLocked(void) {
  gimbal_target_input.yaw_velocity_rad_s = 0.0f;
  gimbal_target_input.yaw_acceleration_rad_s2 = 0.0f;
  gimbal_target_input.pitch_velocity_rad_s = 0.0f;
  gimbal_target_input.pitch_acceleration_rad_s2 = 0.0f;
  gimbal_target_input.trajectory_active = 0U;
}

static void Gimbal_TargetSetHoldLocked(float yaw, float pitch) {
  Gimbal_TargetClearTrajectoryLocked();
  gimbal_target_input.yaw_rad = yaw;
  gimbal_target_input.pitch_rad = pitch;
  gimbal_target_input.yaw_valid = 1U;
  gimbal_target_input.pitch_valid = 1U;
  Gimbal_TargetCommitLocked();
}

static void Gimbal_TargetDisableLocked(void) {
  Gimbal_TargetClearTrajectoryLocked();
  gimbal_target_input.yaw_valid = 0U;
  gimbal_target_input.pitch_valid = 0U;
  Gimbal_TargetCommitLocked();
}

static uint8_t Gimbal_ParseTrajectory(const uint8_t *data, uint16_t length) {
  VisionToGimbalPacket_t packet;
  if (data == NULL || length != sizeof(packet) || data[0] != 'S' ||
      data[1] != 'P')
    return 0U;
  memcpy(&packet, data, sizeof(packet));
  if (CRC16_Calc(data, sizeof(packet) - sizeof(packet.crc16), CRC16_INIT) !=
      packet.crc16) {
    BSP_USB_Printf("err:V2G,crc\r\n");
    return 1U;
  }
  /* 模式 0 表示空闲；模式 2 涉及开火，台架适配器没有接入开火控制。 */
  if (!isfinite(packet.yaw) ||
      !isfinite(packet.yaw_vel) || !isfinite(packet.yaw_acc) ||
      !isfinite(packet.pitch) || !isfinite(packet.pitch_vel) ||
      !isfinite(packet.pitch_acc)) {
    BSP_USB_Printf("err:V2G,range\r\n");
    return 1U;
  }
  if (packet.mode == 0U) {
    Gimbal_SerialStop(GIMBAL_TEST_STOP_COMMAND);
    return 1U;
  }
  if (packet.mode != 1U) {
    BSP_USB_Printf("err:V2G,mode\r\n");
    return 1U;
  }
  if (fabsf(packet.yaw_vel) > 20.0f || fabsf(packet.pitch_vel) > 12.0f ||
      fabsf(packet.yaw_acc) > 160.0f || fabsf(packet.pitch_acc) > 120.0f ||
      fabsf(packet.pitch) > GIMBAL_PITCH_SAFE_LIMIT_RAD) {
    BSP_USB_Printf("err:V2G,limit\r\n");
    return 1U;
  }
  float yaw = packet.yaw;
  CircleAdd(&yaw, 0.0f, M_2PI);
  osKernelLock();
  if (gimbal_serial_control_active == 0U || gimbal_test_enable == 0U) {
    osKernelUnlock();
    BSP_USB_Printf("err:V2G,disabled\r\n");
    return 1U;
  }
  gimbal_target_input.yaw_rad = yaw;
  gimbal_target_input.pitch_rad = packet.pitch;
  gimbal_target_input.yaw_velocity_rad_s = packet.yaw_vel;
  gimbal_target_input.yaw_acceleration_rad_s2 = packet.yaw_acc;
  gimbal_target_input.pitch_velocity_rad_s = packet.pitch_vel;
  gimbal_target_input.pitch_acceleration_rad_s2 = packet.pitch_acc;
  gimbal_target_input.yaw_valid = 1U;
  gimbal_target_input.pitch_valid = 1U;
  gimbal_target_input.trajectory_active = 1U;
  Gimbal_TargetCommitLocked();
  osKernelUnlock();
  return 1U;
}
/* 私有函数 */
static float FireWater_Safe(float value) {
  return isfinite(value) ? value : 0.0f;
}

static float Angle_Degrees360(float radians) {
  if (!isfinite(radians)) return 0.0f;
  float degrees = fmodf(radians * M_RAD2DEG_MULT, 360.0f);
  if (degrees < 0.0f) degrees += 360.0f;
  if (degrees >= 360.0f) degrees -= 360.0f;
  return degrees;
}

static void Gimbal_SerialStop(uint8_t reason) {
  osKernelLock();
  gimbal_test_enable = 0U;
  gimbal_serial_control_active = 0U;
  Gimbal_TargetDisableLocked();
  gimbal_ladrc_pit_enable = 0U;
  gimbal_yaw_chirp_active = 0U;
  gimbal_test_stop_reason = reason;
  osKernelUnlock();
}

static uint8_t Gimbal_ParseNumber(const char *text, float *value) {
  char *end;
  *value = strtof(text, &end);
  return end != text && *end == '\0' && isfinite(*value);
}

static uint8_t Gimbal_LADRCParamsSafe(const LADRC_Params_t *p,
                                      float max_output) {
  return p->b0 >= 10.0f && p->b0 <= 2000.0f && p->wc >= 0.2f &&
         p->wc <= 50.0f && p->w0 >= 0.5f && p->w0 <= 200.0f &&
         p->out_limit >= 0.005f && p->out_limit <= max_output;
}

static uint8_t Gimbal_ParseLADRCParams(const char *text, LADRC_Params_t *p) {
  float *value[4] = {&p->b0, &p->wc, &p->w0, &p->out_limit};
  const char *cursor = text;
  for (uint8_t k = 0U; k < 4U; k++) {
    char *end;
    *value[k] = strtof(cursor, &end);
    if (end == cursor || !isfinite(*value[k])) return 0U;
    if (k < 3U) {
      if (*end != ',') return 0U;
      cursor = end + 1;
    } else if (*end != '\0') {
      return 0U;
    }
  }
  return 1U;
}

static void Gimbal_CalibrateGyro(void) {
  enum { sample_count = 750U };
  const float sample_delay_s = 0.020f;
  const uint32_t sample_delay_ticks =
      (uint32_t)(sample_delay_s * (float)osKernelGetTickFreq()) > 0U
          ? (uint32_t)(sample_delay_s * (float)osKernelGetTickFreq())
          : 1U;
  const float rate_limit = 3.0f * M_DEG2RAD_MULT;
  const float noise_limit = 0.5f * M_DEG2RAD_MULT;

  if (gimbal_test_enable != 0U || gimbal_serial_control_active != 0U) {
    BSP_USB_Printf("err:GCAL,stop_first\r\n");
    return;
  }
  if (!isfinite(gimbal_imu_temperature_c) ||
      gimbal_imu_temperature_c < 38.0f ||
      gimbal_imu_temperature_c > 42.0f) {
    BSP_USB_Printf("err:GCAL,temp=%.2f,need=38..42\r\n",
                   gimbal_imu_temperature_c);
    return;
  }

  BSP_USB_Printf("ack:GCAL,start,temp=%.2f,seconds=%.1f\r\n",
                 gimbal_imu_temperature_c,
                 (float)sample_count * sample_delay_s);

  float mean[3] = {0.0f, 0.0f, 0.0f};
  float m2[3] = {0.0f, 0.0f, 0.0f};
  for (uint32_t n = 1U; n <= sample_count; n++) {
    osDelay(sample_delay_ticks);

    AHRS_Gyro_t gyro;
    AHRS_Accl_t accl;
    float temperature;
    osKernelLock();
    gyro = gimbal.feedback.gyro;
    accl = gimbal.feedback.accl;
    temperature = gimbal_imu_temperature_c;
    const uint8_t stopped =
        gimbal_test_enable == 0U && gimbal_serial_control_active == 0U;
    osKernelUnlock();

    const float accl_norm =
        sqrtf(accl.x * accl.x + accl.y * accl.y + accl.z * accl.z);
    if (stopped == 0U || !isfinite(gyro.x) || !isfinite(gyro.y) ||
        !isfinite(gyro.z) || !isfinite(accl_norm) ||
        fabsf(gyro.x) >= rate_limit || fabsf(gyro.y) >= rate_limit ||
        fabsf(gyro.z) >= rate_limit || accl_norm < 0.85f ||
        accl_norm > 1.15f || temperature < 38.0f || temperature > 42.0f) {
      BSP_USB_Printf("err:GCAL,moving_or_temp,temp=%.2f\r\n", temperature);
      return;
    }

    const float value[3] = {gyro.x, gyro.y, gyro.z};
    for (uint8_t axis = 0U; axis < 3U; axis++) {
      const float delta = value[axis] - mean[axis];
      mean[axis] += delta / (float)n;
      m2[axis] += delta * (value[axis] - mean[axis]);
    }
  }

  float deviation[3];
  for (uint8_t axis = 0U; axis < 3U; axis++)
    deviation[axis] = sqrtf(m2[axis] / (float)(sample_count - 1U));
  if (deviation[0] > noise_limit || deviation[1] > noise_limit ||
      deviation[2] > noise_limit) {
    BSP_USB_Printf("err:GCAL,noise=%.3f,%.3f,%.3fdeg_s\r\n",
                   deviation[0] * M_RAD2DEG_MULT,
                   deviation[1] * M_RAD2DEG_MULT,
                   deviation[2] * M_RAD2DEG_MULT);
    return;
  }

  Config_t cfg;
  Config_Get(&cfg);
  /* 采样值已扣除当前静态零偏，因此把剩余的静止均值叠加到原零偏。 */
  cfg.cali.bmi088.gyro_offset.x =
      task_runtime.cfg.cali.bmi088.gyro_offset.x + mean[0];
  cfg.cali.bmi088.gyro_offset.y =
      task_runtime.cfg.cali.bmi088.gyro_offset.y + mean[1];
  cfg.cali.bmi088.gyro_offset.z =
      task_runtime.cfg.cali.bmi088.gyro_offset.z + mean[2];
  Config_Set(&cfg);

  Config_t saved_cfg;
  Config_Get(&saved_cfg);
  if (!isfinite(saved_cfg.cali.bmi088.gyro_offset.x) ||
      !isfinite(saved_cfg.cali.bmi088.gyro_offset.y) ||
      !isfinite(saved_cfg.cali.bmi088.gyro_offset.z) ||
      saved_cfg.cali.bmi088.gyro_offset.x != cfg.cali.bmi088.gyro_offset.x ||
      saved_cfg.cali.bmi088.gyro_offset.y != cfg.cali.bmi088.gyro_offset.y ||
      saved_cfg.cali.bmi088.gyro_offset.z != cfg.cali.bmi088.gyro_offset.z) {
    BSP_USB_Printf("err:GCAL,flash_verify\r\n");
    return;
  }

  osKernelLock();
  task_runtime.cfg.cali.bmi088 = saved_cfg.cali.bmi088;
  osKernelUnlock();
  BSP_USB_Printf(
      "ack:GCAL,offset=%.5f,%.5f,%.5fdeg_s,noise=%.3f,%.3f,%.3fdeg_s\r\n",
      cfg.cali.bmi088.gyro_offset.x * M_RAD2DEG_MULT,
      cfg.cali.bmi088.gyro_offset.y * M_RAD2DEG_MULT,
      cfg.cali.bmi088.gyro_offset.z * M_RAD2DEG_MULT,
      deviation[0] * M_RAD2DEG_MULT,
      deviation[1] * M_RAD2DEG_MULT,
      deviation[2] * M_RAD2DEG_MULT);
}

/* 台架命令使用 ASCII，以回车或换行结尾。 */
static void Gimbal_PrintFault(void) {
  GimbalFaultSnapshot_t fault;
  GimbalProtectionStatus_t live;
  osKernelLock();
  fault = gimbal_fault_snapshot;
  live = gimbal_protection_status;
  osKernelUnlock();
  BSP_USB_Printf(
      "ack:FAULT,reason=%lu,tick=%lu,trips=%lu,latched=%lu,"
      "imu_ms=%lu,acc_ms=%lu,rx_ms=%lu/%lu,tx_ms=%lu,out_ms=%lu,"
      "esr=0x%08lX,tsr=0x%08lX,drop=%lu,imu_err=%lu,"
      "bad_rx=%lu/%lu,bad_out=%lu,pitch_en=%lu,serial=%lu,mismatch=%lu/%lu,"
      "pit_deg=%.3f,prev_deg=%.3f,target_deg=%.3f,"
      "gyro=%.3f/%.3f/%.3f,out=%.4f/%.4f,"
      "current=%.4f/%.4f,temp=%.1f/%.1f,"
      "live_imu_ms=%lu,live_acc_ms=%lu,live_rx_ms=%lu/%lu\r\n",
      (unsigned long)fault.reason, (unsigned long)fault.tick,
      (unsigned long)live.trip_count, (unsigned long)live.fault_latched,
      (unsigned long)fault.link.imu_age_ms,
      (unsigned long)fault.link.accl_age_ms,
      (unsigned long)fault.link.feedback_age_ms[0],
      (unsigned long)fault.link.feedback_age_ms[1],
      (unsigned long)fault.link.tx_age_ms, (unsigned long)fault.output_age_ms,
      (unsigned long)fault.can_esr, (unsigned long)fault.can_tsr,
      (unsigned long)fault.link.rx_queue_drop_count,
      (unsigned long)fault.imu_io_error_count,
      (unsigned long)fault.invalid_feedback_count[0],
      (unsigned long)fault.invalid_feedback_count[1],
      (unsigned long)fault.invalid_output_count,
      (unsigned long)fault.pitch_control_enabled,
      (unsigned long)fault.serial_control_active,
      (unsigned long)fault.mismatch_count[0],
      (unsigned long)fault.mismatch_count[1],
      fault.attitude.pit * M_RAD2DEG_MULT,
      fault.previous_pitch * M_RAD2DEG_MULT,
      fault.pitch_target * M_RAD2DEG_MULT,
      fault.gyro.x, fault.gyro.y, fault.gyro.z,
      fault.output[0], fault.output[1], fault.current[0], fault.current[1],
      fault.temperature[0], fault.temperature[1],
      (unsigned long)live.imu_age_ms, (unsigned long)live.accl_age_ms,
      (unsigned long)live.feedback_age_ms[0],
      (unsigned long)live.feedback_age_ms[1]);
  return;
}

static void Gimbal_ParseCommand(char *cmd) {
  /* 命令名不区分大小写；数字指数接受大写 E。 */
  for (char *p = cmd; *p != '\0'; ++p) {
    if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 'a' + 'A');
  }
  if (strcmp(cmd, "HELP") == 0) {
    BSP_USB_Printf("ack:HELP,STOP ENABLE=1 ENABLE=YAW GET FAULT IMU GCAL HOLD CENTER "
                   "PITCH=0/1 CANSTAT "
                   "YAWREL= YAWABS= PITREL= PITABS=\r\n"
                   "tuning: YCHIRP=UP/DOWN YPARAM=b0,wc,w0,limit "
                   "PPARAM=b0,wc,w0,limit STICKFF=0/1\r\n");
    return;
  }
  if (strcmp(cmd, "STOP") == 0 || strcmp(cmd, "ENABLE=0") == 0) {
    Gimbal_SerialStop(GIMBAL_TEST_STOP_COMMAND);
    BSP_USB_Printf("ack:STOP\r\n");
    return;
  }

  if (strcmp(cmd, "PING") == 0) {
    return;
  }

  if (strcmp(cmd, "PROTO?") == 0) {
    BSP_USB_Printf("ack:PROTO=SPV2,TRAJ,CRC16\r\n");
    return;
  }

  if (strcmp(cmd, "IMU") == 0) {
    AHRS_Gyro_t gyro;
    BMI088_Cali_t cali;
    float temperature;
    float heater_duty;
    osKernelLock();
    gyro = gimbal.feedback.gyro;
    cali = task_runtime.cfg.cali.bmi088;
    temperature = gimbal_imu_temperature_c;
    heater_duty = gimbal_imu_heater_duty;
    osKernelUnlock();
    BSP_USB_Printf(
        "ack:IMU,temp=%.2f,gyro=%.4f,%.4f,%.4fdeg_s,"
        "offset=%.5f,%.5f,%.5fdeg_s,heat=%.3f\r\n",
        temperature, gyro.x * M_RAD2DEG_MULT, gyro.y * M_RAD2DEG_MULT,
        gyro.z * M_RAD2DEG_MULT,
        cali.gyro_offset.x * M_RAD2DEG_MULT,
        cali.gyro_offset.y * M_RAD2DEG_MULT,
        cali.gyro_offset.z * M_RAD2DEG_MULT, heater_duty);
    return;
  }

  if (strcmp(cmd, "GCAL") == 0) {
    Gimbal_CalibrateGyro();
    return;
  }

  if (strcmp(cmd, "ENABLE=1") == 0 || strcmp(cmd, "ENABLE=YAW") == 0) {
    const uint8_t pitch_enabled = cmd[7] == '1';
    const float yaw = gimbal.feedback.eulr.imu.yaw;
    const float pit = gimbal.feedback.eulr.imu.pit;
    if (!isfinite(yaw) || !isfinite(pit)) {
      Gimbal_SerialStop(GIMBAL_TEST_STOP_INVALID_FEEDBACK);
      BSP_USB_Printf("err:ENABLE,feedback\r\n");
      return;
    }
    osKernelLock();
    gimbal_yaw_test_origin_rad = yaw;
    gimbal_pit_test_origin_rad = pit;
    Gimbal_TargetSetHoldLocked(yaw, pit);
    gimbal_ladrc_yaw_enable = 1U;
    /* 先选定双轴或仅 Yaw，再发布使能状态。 */
    gimbal_ladrc_pit_enable = pitch_enabled;
    gimbal_test_stop_reason = GIMBAL_TEST_STOP_NONE;
    gimbal_yaw_chirp_active = 0U;
    gimbal_serial_control_active = 1U;
    gimbal_test_enable = 1U;
    osKernelUnlock();
    BSP_USB_Printf("ack:ENABLE,yaw=%.3f,pit=%.3f\r\n",
                   yaw * M_RAD2DEG_MULT, pit * M_RAD2DEG_MULT);
    return;
  }

  if (strcmp(cmd, "HOLD") == 0) {
    if (gimbal_serial_control_active == 0U) {
      BSP_USB_Printf("err:HOLD,disabled\r\n");
      return;
    }
    osKernelLock();
    gimbal_yaw_chirp_active = 0U;
    Gimbal_TargetSetHoldLocked(gimbal.feedback.eulr.imu.yaw,
                               gimbal.feedback.eulr.imu.pit);
    osKernelUnlock();
    BSP_USB_Printf("ack:HOLD\r\n");
    return;
  }

  if (strcmp(cmd, "CENTER") == 0) {
    if (gimbal_serial_control_active == 0U) {
      BSP_USB_Printf("err:CENTER,disabled\r\n");
      return;
    }
    osKernelLock();
    gimbal_yaw_chirp_active = 0U;
    Gimbal_TargetSetHoldLocked(gimbal_yaw_test_origin_rad,
                               gimbal_pit_test_origin_rad);
    osKernelUnlock();
    BSP_USB_Printf("ack:CENTER\r\n");
    return;
  }

  if (strcmp(cmd, "YCHIRP=UP") == 0 ||
      strcmp(cmd, "YCHIRP=DOWN") == 0) {
    if (gimbal_serial_control_active == 0U || gimbal_test_enable == 0U) {
      BSP_USB_Printf("err:YCHIRP,state\r\n");
      return;
    }
    osKernelLock();
    Gimbal_TargetClearTrajectoryLocked();
    gimbal_yaw_chirp_down = strcmp(cmd, "YCHIRP=DOWN") == 0 ? 1U : 0U;
    gimbal_yaw_chirp_start_tick = osKernelGetTickCount();
    gimbal_yaw_chirp_active = 1U;
    Gimbal_TargetCommitLocked();
    osKernelUnlock();
    BSP_USB_Printf("ack:YCHIRP=%s\r\n",
                   gimbal_yaw_chirp_down != 0U ? "DOWN" : "UP");
    return;
  }

  if (strcmp(cmd, "PITCH=0") == 0) {
    osKernelLock();
    Gimbal_TargetClearTrajectoryLocked();
    Gimbal_TargetCommitLocked();
    gimbal_ladrc_pit_enable = 0U;
    osKernelUnlock();
    BSP_USB_Printf("ack:PITCH=0\r\n");
    return;
  }
  if (strcmp(cmd, "PITCH=1") == 0) {
    if (gimbal_serial_control_active == 0U) {
      BSP_USB_Printf("err:PITCH,disabled\r\n");
      return;
    }
    osKernelLock();
    Gimbal_TargetClearTrajectoryLocked();
    gimbal_target_input.pitch_rad = gimbal.feedback.eulr.imu.pit;
    gimbal_target_input.pitch_valid = 1U;
    Gimbal_TargetCommitLocked();
    gimbal_ladrc_pit_enable = 1U;
    osKernelUnlock();
    BSP_USB_Printf("ack:PITCH=1\r\n");
    return;
  }

  if (strcmp(cmd, "FAULT") == 0) {
    Gimbal_PrintFault();
    return;
  }

  if (strcmp(cmd, "CANSTAT") == 0) {
    osKernelLock();
    const GimbalCANTxHealth_t yaw = gimbal_can_tx_health[CAN_MOTOR_GIMBAL_YAW];
    const GimbalCANTxHealth_t pitch = gimbal_can_tx_health[CAN_MOTOR_GIMBAL_PIT];
    const uint32_t yaw_rx = gimbal_protection_status.feedback_count[GIMBAL_ACTR_YAW_IDX];
    const uint32_t pitch_rx = gimbal_protection_status.feedback_count[GIMBAL_ACTR_PIT_IDX];
    const uint32_t rx_drop = gimbal_protection_status.rx_queue_drop_count;
    const uint8_t recovery1 = can_recovery_state[BSP_CAN_1];
    const uint8_t recovery2 = can_recovery_state[BSP_CAN_2];
    const uint32_t off1 = can_bus_off_count[BSP_CAN_1];
    const uint32_t off2 = can_bus_off_count[BSP_CAN_2];
    osKernelUnlock();
    BSP_USB_Printf(
        "ack:CANSTAT,yaw=%lu,%lu,%lu,%lu,%lu,%08lX,%08lX,"
        "pitch=%lu,%lu,%lu,%lu,%lu,%08lX,%08lX,rx_drop=%lu,"
        "recovery=%u,%u,bus_off=%lu,%lu\r\n",
        (unsigned long)yaw_rx, (unsigned long)yaw.success_count,
        (unsigned long)yaw.failure_count, (unsigned long)yaw.deferred_count,
        (unsigned long)yaw.free_mailboxes, (unsigned long)yaw.tx_status_register,
        (unsigned long)yaw.bus_esr,
        (unsigned long)pitch_rx, (unsigned long)pitch.success_count,
        (unsigned long)pitch.failure_count, (unsigned long)pitch.deferred_count,
        (unsigned long)pitch.free_mailboxes, (unsigned long)pitch.tx_status_register,
        (unsigned long)pitch.bus_esr, (unsigned long)rx_drop,
        (unsigned)recovery1, (unsigned)recovery2,
        (unsigned long)off1, (unsigned long)off2);
    return;
  }

  if (strcmp(cmd, "GET") == 0) {
    const float yaw_travel =
        CircleError(gimbal.feedback.eulr.imu.yaw, gimbal_yaw_test_origin_rad,
                    M_2PI) *
        M_RAD2DEG_MULT;
    BSP_USB_Printf(
        "ack:GET,en=%u,serial=%u,stop=%u,yaw=%.3f,travel=%.3f,"
        "yp=%.4f,%.4f,%.4f,%.4f,"
        "pp=%.4f,%.4f,%.4f,%.4f,"
        "pit=%.3f,pit_target=%.3f,pitch_enable=%u,stickff=%u\r\n",
        (unsigned int)gimbal_test_enable,
        (unsigned int)gimbal_serial_control_active,
        (unsigned int)gimbal_test_stop_reason,
        gimbal.feedback.eulr.imu.yaw * M_RAD2DEG_MULT, yaw_travel,
        gimbal_ladrc_yaw_param.b0, gimbal_ladrc_yaw_param.wc,
        gimbal_ladrc_yaw_param.w0, gimbal_ladrc_yaw_param.out_limit,
        gimbal_ladrc_pit_param.b0, gimbal_ladrc_pit_param.wc,
        gimbal_ladrc_pit_param.w0, gimbal_ladrc_pit_param.out_limit,
        gimbal.feedback.eulr.imu.pit * M_RAD2DEG_MULT,
        gimbal.setpoint.eulr.pit * M_RAD2DEG_MULT,
        (unsigned int)gimbal_ladrc_pit_enable,
        (unsigned int)gimbal_stick_ff_enable);
    return;
  }

  if (strncmp(cmd, "YPARAM=", 7) == 0 || strncmp(cmd, "PPARAM=", 7) == 0) {
    volatile LADRC_Params_t *params = cmd[0] == 'Y' ?
        &gimbal_ladrc_yaw_param : &gimbal_ladrc_pit_param;
    LADRC_Params_t p;
    if (Gimbal_ParseLADRCParams(cmd + 7, &p) == 0U ||
        Gimbal_LADRCParamsSafe(&p, GIMBAL_NORMALIZED_OUTPUT_MAX) == 0U) {
      BSP_USB_Printf("err:%cPARAM,range\r\n", cmd[0]);
      return;
    }
    osKernelLock();
    *params = p;
    osKernelUnlock();
    BSP_USB_Printf("ack:%cPARAM\r\n", cmd[0]);
    return;
  }

  if (strcmp(cmd, "STICKFF=0") == 0 || strcmp(cmd, "STICKFF=1") == 0) {
    gimbal_stick_ff_enable = cmd[8] == '1';
    BSP_USB_Printf("ack:STICKFF=%u\r\n", (unsigned int)gimbal_stick_ff_enable);
    return;
  }

  float degree;
  const uint8_t yaw_relative = strncmp(cmd, "YAWREL=", 7) == 0;
  const uint8_t yaw_absolute = strncmp(cmd, "YAWABS=", 7) == 0;
  if (yaw_relative || yaw_absolute || strncmp(cmd, "YAW=", 4) == 0) {
    const char *name = yaw_relative ? "YAWREL" : (yaw_absolute ? "YAWABS" : "YAW");
    const char *number = cmd + ((yaw_relative || yaw_absolute) ? 7 : 4);
    if (Gimbal_ParseNumber(number, &degree) == 0U) {
      BSP_USB_Printf("err:%s,range\r\n", name);
      return;
    }

    /* 状态检查和目标提交共用同一把锁，避免保护停机与写目标竞争后仍把目标标为有效。 */
    osKernelLock();
    if (gimbal_serial_control_active == 0U || gimbal_test_enable == 0U) {
      osKernelUnlock();
      BSP_USB_Printf("err:%s,disabled\r\n", name);
      return;
    }
    const float feedback = gimbal.feedback.eulr.imu.yaw;
    if (!isfinite(feedback)) {
      osKernelUnlock();
      BSP_USB_Printf("err:%s,feedback\r\n", name);
      return;
    }
    float target = yaw_relative ? feedback : 0.0f;
    /* 先归一化大角度再转换为弧度。Yaw 按单圈姿态选择最短路径。 */
    CircleAdd(&target, fmodf(degree, 360.0f) * M_DEG2RAD_MULT, M_2PI);
    gimbal_yaw_chirp_active = 0U;
    Gimbal_TargetClearTrajectoryLocked();
    gimbal_target_input.yaw_rad = target;
    gimbal_target_input.yaw_valid = 1U;
    Gimbal_TargetCommitLocked();
    osKernelUnlock();
    BSP_USB_Printf("ack:%s=%.3f\r\n", name,
                   yaw_relative ? degree : Angle_Degrees360(target));
    return;
  }

  const uint8_t pit_relative = strncmp(cmd, "PITREL=", 7) == 0;
  const uint8_t pit_absolute = strncmp(cmd, "PITABS=", 7) == 0;
  if (pit_relative || pit_absolute || strncmp(cmd, "PIT=", 4) == 0) {
    const char *name = pit_relative ? "PITREL" : (pit_absolute ? "PITABS" : "PIT");
    const char *number = cmd + ((pit_relative || pit_absolute) ? 7 : 4);
    if (Gimbal_ParseNumber(number, &degree) == 0U) {
      BSP_USB_Printf("err:%s,range\r\n", name);
      return;
    }

    osKernelLock();
    if (gimbal_serial_control_active == 0U || gimbal_test_enable == 0U ||
        gimbal_ladrc_pit_enable == 0U) {
      osKernelUnlock();
      BSP_USB_Printf("err:%s,disabled\r\n", name);
      return;
    }
    const float feedback = gimbal.feedback.eulr.imu.pit;
    if (!isfinite(feedback)) {
      osKernelUnlock();
      BSP_USB_Printf("err:%s,feedback\r\n", name);
      return;
    }
    const float target = (pit_relative ? feedback : 0.0f) +
                         degree * M_DEG2RAD_MULT;
    if (!isfinite(target) || fabsf(target) > GIMBAL_PITCH_SAFE_LIMIT_RAD) {
      osKernelUnlock();
      BSP_USB_Printf("err:%s,pitch_limit\r\n", name);
      return;
    }
    Gimbal_TargetClearTrajectoryLocked();
    gimbal_target_input.pitch_rad = target;
    gimbal_target_input.pitch_valid = 1U;
    Gimbal_TargetCommitLocked();
    osKernelUnlock();
    BSP_USB_Printf("ack:%s=%.3f\r\n", name, degree);
    return;
  }

  BSP_USB_Printf("err:UNKNOWN\r\n");
}

/* 对外函数 */

/**
 * \brief 按 VOFA+ FireWater 文本协议输出云台数据。
 *
 * \param argument 未使用
 */
void Task_Info(void *argument) {
  (void)argument; /* 未使用argument，消除警告 */

  const uint32_t delay_tick = osKernelGetTickFreq() / TASK_FREQ_INFO;

  /* 等待 USB 枚举和首批云台采样。 */
  osDelay(TASK_INIT_DELAY_INFO);
  BSP_USB_ReadyReceive(osThreadGetId());

  char cmd[64] = {0};
  uint8_t cmd_len = 0U;
  uint8_t cmd_overflow = 0U;
  float yaw_fb_continuous = 0.0f;
  float last_yaw_fb = 0.0f;
  uint8_t yaw_fb_ready = 0U;
  uint32_t tick = osKernelGetTickCount();
  while (1) {
#ifdef DEBUG
    /* 记录任务所使用的的栈空间 */
    task_runtime.stack_water_mark.info = osThreadGetStackSpace(osThreadGetId());
#endif
    if (osThreadFlagsWait(SIGNAL_BSP_USB_BUF_RECV, osFlagsWaitAny, 0U) <
        osFlagsError) {
      const uint16_t rx_len = usb_rx_len;
      usb_rx_len = 0U;
      const uint8_t binary_candidate =
          rx_len >= 2U && usb_rx_buf[0] == 'S' && usb_rx_buf[1] == 'P';
      if (!binary_candidate || !Gimbal_ParseTrajectory(usb_rx_buf, rx_len)) {
        for (uint32_t i = 0U; i < rx_len; i++) {
          char ch = (char)usb_rx_buf[i];
          if (ch == '\r' || ch == '\n') {
            cmd[cmd_len] = '\0';
            if (cmd_len != 0U && cmd_overflow == 0U) {
              Gimbal_ParseCommand(cmd);
              /* GCAL 等长命令执行后重新安排遥测周期，避免补发大量积压帧。 */
              tick = osKernelGetTickCount();
            }
            if (cmd_overflow != 0U) BSP_USB_Printf("err:COMMAND,too_long\r\n");
            cmd_len = 0U;
            cmd_overflow = 0U;
          } else if (cmd_overflow == 0U && cmd_len < sizeof(cmd) - 1U) {
            cmd[cmd_len++] = ch;
          } else {
            cmd_overflow = 1U;
          }
        }
      }
      BSP_USB_ReadyReceive(osThreadGetId());
    }

    float yaw_sp;
    float yaw_fb;
    float yaw_rate;
    float pid_angle_err;
    float yaw_rate_sp;
    float yaw_rate_err;
    float yaw_out;
    float yaw_encoder;
    float pit_sp;
    float pit_fb;
    float pit_rate;
    float pit_ctrl_angle_err;
    float pit_rate_sp;
    float pit_rate_err;
    float pit_out;
    float pit_control_target;
    float pit_ladrc_output;
    uint8_t pit_limit_active;
    uint8_t mode;
    uint8_t enable;
    float yaw_actual_current;
    float pit_actual_current;
    float yaw_temp;
    float pit_temp;
    float yaw_origin;
    uint8_t stop_reason;
    float yaw_friction_ff;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float accl_x;
    float accl_y;
    float accl_z;
    float roll_fb;
    float bullet_speed_mps;
    uint32_t can_tx_last_success_tick;
    uint32_t can_tx_failure_count;
    uint16_t yaw_current_mismatch_count;
    uint16_t pit_current_mismatch_count;

    /* 锁内复制同一时刻的数据，解锁后再打印。 */
    osKernelLock();
    yaw_sp = gimbal.setpoint.eulr.yaw;
    yaw_fb = gimbal.feedback.eulr.imu.yaw;
    yaw_rate = gimbal.feedback.eulr_rate.z;
    // 角度误差和速度误差都按控制方向计算，速度参考来自摇杆前馈
    pid_angle_err = CircleError(yaw_sp, yaw_fb, M_2PI);
    yaw_rate_sp = gimbal.reference_rate[GIMBAL_ACTR_YAW_IDX];
    yaw_rate_err = yaw_rate_sp - yaw_rate;
    yaw_out = gimbal.out[GIMBAL_ACTR_YAW_IDX];
    yaw_encoder = gimbal.feedback.eulr.encoder.yaw;
    pit_sp = gimbal.setpoint.eulr.pit;
    pit_fb = gimbal.feedback.eulr.imu.pit;
    pit_rate = gimbal.feedback.eulr_rate.y;
    pit_ctrl_angle_err = CircleError(pit_sp, pit_fb, M_2PI);
    pit_rate_sp = gimbal.reference_rate[GIMBAL_ACTR_PIT_IDX];
    pit_rate_err = pit_rate_sp - pit_rate;
    pit_out = gimbal.out[GIMBAL_ACTR_PIT_IDX];
    pit_control_target = gimbal.setpoint.eulr.pit;
    pit_ladrc_output = gimbal.ladrc[GIMBAL_ACTR_PIT_IDX].output;
    pit_limit_active = gimbal.pit_limit_active;
    mode = (uint8_t)gimbal.mode;
    enable = gimbal_test_enable;
    yaw_actual_current = gimbal.feedback.motor.yaw_current;
    pit_actual_current = gimbal.feedback.motor.pit_current;
    yaw_temp = gimbal.feedback.motor.yaw_temp;
    pit_temp = gimbal.feedback.motor.pit_temp;
    yaw_origin = gimbal_yaw_test_origin_rad;
    stop_reason = gimbal_test_stop_reason;
    yaw_friction_ff = 0.0f; /* 已移除外部摩擦前馈，列保留以兼容上位机 */
    gyro_x = gimbal.feedback.gyro.x;
    gyro_y = gimbal.feedback.gyro.y;
    gyro_z = gimbal.feedback.gyro.z;
    accl_x = gimbal.feedback.accl.x;
    accl_y = gimbal.feedback.accl.y;
    accl_z = gimbal.feedback.accl.z;
    roll_fb = gimbal.feedback.eulr.imu.rol;
    bullet_speed_mps = 0.0f; /* 本固件没有弹速测量来源。 */
    const uint8_t tx_axis =
        CAN_GimbalWorstTxAxis(osKernelGetTickCount(), gimbal_ladrc_pit_enable);
    can_tx_last_success_tick = gimbal_can_tx_health[tx_axis].last_success_tick;
    can_tx_failure_count = gimbal_can_tx_health[CAN_MOTOR_GIMBAL_YAW].failure_count +
                          gimbal_can_tx_health[CAN_MOTOR_GIMBAL_PIT].failure_count;
    yaw_current_mismatch_count =
        gimbal_actuator_mismatch_count[GIMBAL_ACTR_YAW_IDX];
    pit_current_mismatch_count =
        gimbal_actuator_mismatch_count[GIMBAL_ACTR_PIT_IDX];
    osKernelUnlock();

    const uint32_t telemetry_tick = osKernelGetTickCount();
    const float can_tx_age_ms =
        (float)(uint32_t)(telemetry_tick - can_tx_last_success_tick) * 1000.0f /
        (float)osKernelGetTickFreq();
    const float yaw_current_mismatch_ms =
        (float)yaw_current_mismatch_count * 1000.0f /
        (float)TASK_FREQ_CTRL_GIMBAL;
    const float pit_current_mismatch_ms =
        (float)pit_current_mismatch_count * 1000.0f /
        (float)TASK_FREQ_CTRL_GIMBAL;

    if (isfinite(yaw_fb)) {
      if (yaw_fb_ready == 0U) {
        yaw_fb_continuous = Angle_Degrees360(yaw_fb);
        yaw_fb_ready = 1U;
      } else {
        yaw_fb_continuous +=
            CircleError(yaw_fb, last_yaw_fb, M_2PI) * M_RAD2DEG_MULT;
      }
      last_yaw_fb = yaw_fb;
    }
    const float yaw_angle_error =
        FireWater_Safe(CircleError(yaw_sp, yaw_fb, M_2PI) * M_RAD2DEG_MULT);
    const float yaw_sp_continuous = yaw_fb_continuous + yaw_angle_error;
    /* Pitch 欧拉角带符号（−90° 到 +90°），遥测不回绕为 0° 到 360°；闭环内部仍使用弧度。 */
    const float pit_fb_degrees = pit_fb * M_RAD2DEG_MULT;
    const float pit_angle_error =
        FireWater_Safe(CircleError(pit_sp, pit_fb, M_2PI) * M_RAD2DEG_MULT);
    const float pit_sp_degrees = pit_sp * M_RAD2DEG_MULT;

    /* FireWater 字段按固定顺序输出：Yaw 状态（1–12 列）、Pitch 状态（13–26 列）、MCU 时间和双轴电流温度等（27–35 列）、IMU 原始通道及横滚和弹速（36–43 列）、CAN 发送诊断和双轴连续过流时间（44–47 列）。修改注释时不要调整字段顺序或单位。 */
    BSP_USB_Printf(
        "yaw:%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%u,%u,%u,"
        "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%u,%u,%.6f,%u,%.6f,"
        "%.6f,%.6f,%.6f,%.6f,%.6f,%u,%.6f,%.6f,%.6f,"
        "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
        "%.3f,%u,%.3f,%.3f\r\n",
        FireWater_Safe(yaw_sp_continuous), FireWater_Safe(yaw_fb_continuous),
        FireWater_Safe(yaw_rate * M_RAD2DEG_MULT),
        yaw_angle_error,
        FireWater_Safe(pid_angle_err * M_RAD2DEG_MULT),
        FireWater_Safe(yaw_rate_sp * M_RAD2DEG_MULT),
        FireWater_Safe(yaw_rate_err * M_RAD2DEG_MULT), FireWater_Safe(yaw_out),
        Angle_Degrees360(yaw_encoder), 0U, /* 第 10 列保留。 */
        (unsigned int)mode, (unsigned int)enable,
        FireWater_Safe(pit_sp_degrees), FireWater_Safe(pit_fb_degrees),
        FireWater_Safe(pit_rate * M_RAD2DEG_MULT), pit_angle_error,
        FireWater_Safe(pit_ctrl_angle_err * M_RAD2DEG_MULT),
        FireWater_Safe(pit_rate_sp * M_RAD2DEG_MULT),
        FireWater_Safe(pit_rate_err * M_RAD2DEG_MULT), FireWater_Safe(pit_out),
        0.0, /* 第 21 列保留。 */
        (unsigned int)gimbal_ladrc_pit_enable,
        (unsigned int)gimbal_target_input.pitch_valid,
        FireWater_Safe(pit_control_target * M_RAD2DEG_MULT),
        (unsigned int)pit_limit_active, FireWater_Safe(pit_ladrc_output),
        (float)osKernelGetTickCount() / (float)osKernelGetTickFreq(),
        FireWater_Safe(yaw_actual_current), FireWater_Safe(pit_actual_current),
        FireWater_Safe(yaw_temp), FireWater_Safe(pit_temp),
        (unsigned int)stop_reason,
        FireWater_Safe(yaw_origin * M_RAD2DEG_MULT),
        FireWater_Safe(CircleError(yaw_fb, yaw_origin, M_2PI) *
                       M_RAD2DEG_MULT),
        FireWater_Safe(yaw_friction_ff),
        FireWater_Safe(gyro_x * M_RAD2DEG_MULT),
        FireWater_Safe(gyro_y * M_RAD2DEG_MULT),
        FireWater_Safe(gyro_z * M_RAD2DEG_MULT),
        FireWater_Safe(accl_x), FireWater_Safe(accl_y), FireWater_Safe(accl_z),
        FireWater_Safe(roll_fb * M_RAD2DEG_MULT),
        FireWater_Safe(bullet_speed_mps), FireWater_Safe(can_tx_age_ms),
        (unsigned int)can_tx_failure_count,
        FireWater_Safe(yaw_current_mismatch_ms),
        FireWater_Safe(pit_current_mismatch_ms));

    tick += delay_tick;
    osDelayUntil(tick);
  }
}
