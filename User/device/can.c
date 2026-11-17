/*
  CAN总线上的设
  将所有CAN总线上挂载的设抽象成一设进行配和控制
*/

/* Includes ----------------------------------------------------------------- */
#include "can.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

#include "bsp/can.h"
#include "bsp/mm.h"
#include "component/user_math.h"
#include "component/gimbal_safety.h"

/* Private define ----------------------------------------------------------- */
/* 云台 GM6020 只用电流控制，ID5 和 ID6 共用该帧号。 */
#define CAN_GM6020_CURRENT_CTRL_ID (0x2FEU)

/* id		feedback id		control id */
/* 1-4		0x201 to 0x204  0x200 */
/* 5-6		0x205 to 0x208  0x1ff */
#define CAN_M3508_M2006_FB_ID_BASE (0x201)
#define CAN_M3508_M2006_CTRL_ID_BASE (0x200)
#define CAN_M3508_M2006_CTRL_ID_EXTAND (0x1ff)
#define CAN_M3508_M2006_ID_SETTING_ID (0x700)

/* 电机最大控制输出绝对值 */
#define CAN_GM6020_MAX_ABS_LSB (16384)
#define CAN_M3508_MAX_ABS_LSB (16384)
#define CAN_M2006_MAX_ABS_LSB (10000)

#define CAN_MOTOR_TX_BUF_SIZE (8)
#define CAN_MOTOR_RX_BUF_SIZE (8)

#define CAN_MOTOR_ENC_RES (8192)  /* 电机编码器分辨率 */
#define CAN_MOTOR_CUR_RES (16384) /* 电机转矩电流分辨率 */

#define CAN_MOTOR_RX_FIFO CAN_RX_FIFO0

/* CAN2 motor feedback uses FIFO1, matching the registered callback. */
#define CAN_SECOND_BUS_RX_FIFO CAN_RX_FIFO1

/* Private macro ------------------------------------------------------------ */
/* Private typedef ---------------------------------------------------------- */
/* Private variables -------------------------------------------------------- */
static CAN_RawRx_t raw_rx1;
static CAN_RawRx_t raw_rx2;
static CAN_RawTx_t raw_tx;

static osThreadId_t thread_alert;
static CAN_t *gcan;
static bool inited = false;

/* Private function  -------------------------------------------------------- */
static void CAN_Motor_DecodeMotion(CAN_MotorFeedback_t *feedback,
                                  const uint8_t *raw, float max_abs_current) {
  int16_t raw_current = (int16_t)((raw[4] << 8) | raw[5]);
  feedback->rotor_speed = (int16_t)((raw[2] << 8) | raw[3]);
  feedback->torque_current =
      raw_current * max_abs_current / (float)CAN_MOTOR_CUR_RES;
  feedback->temp = raw[6];
}

static void CAN_Motor_Decode(CAN_MotorFeedback_t *feedback,
                             const uint8_t *raw, float max_abs_current) {
  const uint16_t raw_angle = (uint16_t)((raw[0] << 8) | raw[1]);
  feedback->rotor_angle = raw_angle / (float)CAN_MOTOR_ENC_RES * M_2PI;
  CAN_Motor_DecodeMotion(feedback, raw, max_abs_current);
}

static void CAN_CAN1RxFifoMsgPendingCallback(void) {
  if (gcan == NULL) return;
  if (HAL_CAN_GetRxMessage(BSP_CAN_GetHandle(BSP_CAN_1), CAN_MOTOR_RX_FIFO,
                           &raw_rx1.rx_header, raw_rx1.rx_data) != HAL_OK)
    return;
  raw_rx1.bus = BSP_CAN_1;
  raw_rx1.receive_tick = osKernelGetTickCount();
  if (osMessageQueuePut(gcan->msgq_raw, &raw_rx1, 0, 0) != osOK)
    gcan->rx_queue_drop_count++;
}

static void CAN_CAN2RxFifoMsgPendingCallback(void) {
  if (gcan == NULL) return;
  if (HAL_CAN_GetRxMessage(BSP_CAN_GetHandle(BSP_CAN_2), CAN_SECOND_BUS_RX_FIFO,
                           &raw_rx2.rx_header, raw_rx2.rx_data) != HAL_OK)
    return;
  raw_rx2.bus = BSP_CAN_2;
  raw_rx2.receive_tick = osKernelGetTickCount();
  if (osMessageQueuePut(gcan->msgq_raw, &raw_rx2, 0, 0) != osOK)
    gcan->rx_queue_drop_count++;
}

/* Exported functions ------------------------------------------------------- */
int8_t CAN_Init(CAN_t *can, const CAN_Params_t *param) {
  if (can == NULL) return DEVICE_ERR_NULL;
  if (inited) return DEVICE_ERR_INITED;
  if ((thread_alert = osThreadGetId()) == NULL) return DEVICE_ERR_NULL;

  can->msgq_raw = osMessageQueueNew(32, sizeof(CAN_RawRx_t), NULL);
  if (can->msgq_raw == NULL) return DEVICE_ERR;

  can->param = param;
  /* Publish before enabling RX interrupts on an already active motor bus. */
  gcan = can;

  CAN_FilterTypeDef can_filter = {0};

  can_filter.FilterBank = 0;
  can_filter.FilterIdHigh = 0;
  can_filter.FilterIdLow = 0;
  can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
  can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
  can_filter.FilterMaskIdHigh = 0;
  can_filter.FilterMaskIdLow = 0;
  can_filter.FilterActivation = ENABLE;
  can_filter.SlaveStartFilterBank = 14;
  can_filter.FilterFIFOAssignment = CAN_MOTOR_RX_FIFO;

  HAL_CAN_ConfigFilter(BSP_CAN_GetHandle(BSP_CAN_1), &can_filter);
  HAL_CAN_Start(BSP_CAN_GetHandle(BSP_CAN_1));
  BSP_CAN_RegisterCallback(BSP_CAN_1, HAL_CAN_RX_FIFO0_MSG_PENDING_CB,
                           CAN_CAN1RxFifoMsgPendingCallback);
  HAL_CAN_ActivateNotification(BSP_CAN_GetHandle(BSP_CAN_1),
                               CAN_IT_RX_FIFO0_MSG_PENDING);

  can_filter.FilterBank = 14;
  can_filter.FilterFIFOAssignment = CAN_SECOND_BUS_RX_FIFO;

  HAL_CAN_ConfigFilter(BSP_CAN_GetHandle(BSP_CAN_2), &can_filter);
  HAL_CAN_Start(BSP_CAN_GetHandle(BSP_CAN_2));
  BSP_CAN_RegisterCallback(BSP_CAN_2, HAL_CAN_RX_FIFO1_MSG_PENDING_CB,
                           CAN_CAN2RxFifoMsgPendingCallback);
  HAL_CAN_ActivateNotification(BSP_CAN_GetHandle(BSP_CAN_2),
                               CAN_IT_RX_FIFO1_MSG_PENDING);

  gcan = can;
  inited = true;
  return DEVICE_OK;
}

int8_t CAN_Motor_Control(CAN_MotorGroup_t group, CAN_Output_t *output,
                         CAN_t *can) {
  if (output == NULL) return DEVICE_ERR_NULL;
  if (can == NULL) return DEVICE_ERR_NULL;

  int16_t motor1, motor2, motor3, motor4;
  int16_t gimbal_motor;
  int16_t fric1_motor, fric2_motor, trig_motor;
  HAL_StatusTypeDef tx_status = HAL_ERROR;
  switch (group) {
    case CAN_MOTOR_GROUT_CHASSIS:
      motor1 =
          (int16_t)(output->chassis.named.m1 * (float)CAN_M3508_MAX_ABS_LSB);
      motor2 =
          (int16_t)(output->chassis.named.m2 * (float)CAN_M3508_MAX_ABS_LSB);
      motor3 =
          (int16_t)(output->chassis.named.m3 * (float)CAN_M3508_MAX_ABS_LSB);
      motor4 =
          (int16_t)(output->chassis.named.m4 * (float)CAN_M3508_MAX_ABS_LSB);

      raw_tx.tx_header.StdId = CAN_M3508_M2006_CTRL_ID_BASE;
      raw_tx.tx_header.IDE = CAN_ID_STD;
      raw_tx.tx_header.RTR = CAN_RTR_DATA;
      raw_tx.tx_header.DLC = CAN_MOTOR_TX_BUF_SIZE;

      raw_tx.tx_data[0] = (uint8_t)((motor1 >> 8) & 0xFF);
      raw_tx.tx_data[1] = (uint8_t)(motor1 & 0xFF);
      raw_tx.tx_data[2] = (uint8_t)((motor2 >> 8) & 0xFF);
      raw_tx.tx_data[3] = (uint8_t)(motor2 & 0xFF);
      raw_tx.tx_data[4] = (uint8_t)((motor3 >> 8) & 0xFF);
      raw_tx.tx_data[5] = (uint8_t)(motor3 & 0xFF);
      raw_tx.tx_data[6] = (uint8_t)((motor4 >> 8) & 0xFF);
      raw_tx.tx_data[7] = (uint8_t)(motor4 & 0xFF);

      tx_status = HAL_CAN_AddTxMessage(BSP_CAN_GetHandle(can->param->chassis),
                                       &raw_tx.tx_header, raw_tx.tx_data,
                                       &(can->mailbox.chassis));
      break;
    case CAN_MOTOR_GROUT_GIMBAL1:
    case CAN_MOTOR_GROUT_GIMBAL2: {
      /* 双轴指令先一起检查，再按总线分开发送。 */
      if (!GimbalSafety_OutputValid(output->gimbal.named.yaw,
                                    output->gimbal.named.pit)) {
        output->gimbal.named.yaw = 0.0f;
        output->gimbal.named.pit = 0.0f;
        can->gimbal_invalid_output_count++;
      }
      const uint8_t yaw_frame = group == CAN_MOTOR_GROUT_GIMBAL1;
      const float command = yaw_frame ? output->gimbal.named.yaw
                                      : output->gimbal.named.pit;
      gimbal_motor = (int16_t)(command * (float)CAN_GM6020_MAX_ABS_LSB);
      raw_tx.tx_header.StdId = CAN_GM6020_CURRENT_CTRL_ID;
      raw_tx.tx_header.IDE = CAN_ID_STD;
      raw_tx.tx_header.RTR = CAN_RTR_DATA;
      raw_tx.tx_header.DLC = CAN_MOTOR_TX_BUF_SIZE;

      /* 0x2FE 的字节下标 0/1 对应 ID5，2/3 对应 ID6。 */
      const uint8_t slot = yaw_frame ? 0U : 2U;
      memset(raw_tx.tx_data, 0, sizeof(raw_tx.tx_data));
      raw_tx.tx_data[slot] = (uint8_t)((gimbal_motor >> 8) & 0xFF);
      raw_tx.tx_data[slot + 1U] = (uint8_t)(gimbal_motor & 0xFF);

      tx_status = HAL_CAN_AddTxMessage(
          BSP_CAN_GetHandle(yaw_frame ? can->param->gimbal_yaw
                                     : can->param->gimbal_pitch),
          &raw_tx.tx_header, raw_tx.tx_data,
          &can->mailbox.gimbal[yaw_frame ? CAN_MOTOR_GIMBAL_YAW
                                        : CAN_MOTOR_GIMBAL_PIT]);
      break;
    }

    case CAN_MOTOR_GROUT_SHOOT1:
    case CAN_MOTOR_GROUT_SHOOT2:
      fric1_motor =
          (int16_t)(output->shoot.named.fric1 * (float)CAN_M3508_MAX_ABS_LSB);
      fric2_motor =
          (int16_t)(output->shoot.named.fric2 * (float)CAN_M3508_MAX_ABS_LSB);
      trig_motor =
          (int16_t)(output->shoot.named.trig * (float)CAN_M2006_MAX_ABS_LSB);

      raw_tx.tx_header.StdId = CAN_M3508_M2006_CTRL_ID_EXTAND;
      raw_tx.tx_header.IDE = CAN_ID_STD;
      raw_tx.tx_header.RTR = CAN_RTR_DATA;
      raw_tx.tx_header.DLC = CAN_MOTOR_TX_BUF_SIZE;

      raw_tx.tx_data[0] = (uint8_t)((fric1_motor >> 8) & 0xFF);
      raw_tx.tx_data[1] = (uint8_t)(fric1_motor & 0xFF);
      raw_tx.tx_data[2] = (uint8_t)((fric2_motor >> 8) & 0xFF);
      raw_tx.tx_data[3] = (uint8_t)(fric2_motor & 0xFF);
      raw_tx.tx_data[4] = (uint8_t)((trig_motor >> 8) & 0xFF);
      raw_tx.tx_data[5] = (uint8_t)(trig_motor & 0xFF);
      raw_tx.tx_data[6] = 0;
      raw_tx.tx_data[7] = 0;

      tx_status = HAL_CAN_AddTxMessage(BSP_CAN_GetHandle(can->param->shoot),
                                       &raw_tx.tx_header, raw_tx.tx_data,
                                       &(can->mailbox.shoot));
      break;

    default:
      return DEVICE_ERR;
  }
  return tx_status == HAL_OK ? DEVICE_OK : DEVICE_ERR;
}

int8_t CAN_StoreMsg(CAN_t *can, CAN_RawRx_t *can_rx) {
  if (can == NULL) return DEVICE_ERR_NULL;
  if (can_rx == NULL) return DEVICE_ERR_NULL;
  if (can_rx->rx_header.IDE != CAN_ID_STD ||
      can_rx->rx_header.RTR != CAN_RTR_DATA || can_rx->rx_header.DLC != 8U)
    return DEVICE_ERR;

  uint32_t index;
  switch (can_rx->rx_header.StdId) {
    case CAN_M3508_M1_ID:
    case CAN_M3508_M2_ID:
    case CAN_M3508_M3_ID:
    case CAN_M3508_M4_ID:
      index = can_rx->rx_header.StdId - CAN_M3508_M1_ID;
      CAN_Motor_Decode(&(can->motor.chassis.as_array[index]), can_rx->rx_data,
                       CAN_M3508_MAX_ABS_CUR);
      can->chassis_feedback_tick[index] = osKernelGetTickCount();
      can->recive_flag |= 1 << index;
      break;

    case CAN_M3508_FRIC1_ID:
    case CAN_M3508_FRIC2_ID:
    case CAN_M2006_TRIG_ID:
      index = can_rx->rx_header.StdId - CAN_M3508_FRIC1_ID;
      can->recive_flag |= 1 << (index + 6);
      CAN_Motor_Decode(
          &(can->motor.shoot.as_array[index]), can_rx->rx_data,
          can_rx->rx_header.StdId == CAN_M2006_TRIG_ID ? CAN_M2006_MAX_ABS_CUR
                                                       : CAN_M3508_MAX_ABS_CUR);
      break;

    case CAN_GM6020_YAW_ID:
    case CAN_GM6020_PIT_ID: {
      const uint8_t is_yaw = can_rx->rx_header.StdId == CAN_GM6020_YAW_ID;
      if (can_rx->bus != (is_yaw ? can->param->gimbal_yaw
                                 : can->param->gimbal_pitch))
        return DEVICE_ERR;
      index = is_yaw ? CAN_MOTOR_GIMBAL_YAW : CAN_MOTOR_GIMBAL_PIT;
      /* Yaw 使用编码器；Pitch 即使角度字无效，也接收电流、温度和反馈时戳。 */
      if (is_yaw && ((uint16_t)can_rx->rx_data[0] << 8 | can_rx->rx_data[1]) >=
                        CAN_MOTOR_ENC_RES) {
        can->gimbal_invalid_feedback_count[index]++;
        return DEVICE_ERR;
      }
      can->gimbal_feedback_tick[index] = can_rx->receive_tick;
      can->gimbal_feedback_count[index]++;
      can->recive_flag |= 1 << (index + 4);
      CAN_MotorFeedback_t *feedback = &can->motor.gimbal.as_array[index];
      if (is_yaw)
        CAN_Motor_Decode(feedback, can_rx->rx_data, CAN_GM6020_MAX_ABS_CUR);
      else
        CAN_Motor_DecodeMotion(feedback, can_rx->rx_data, CAN_GM6020_MAX_ABS_CUR);
      break;
    }
    default:
      break;
  }
  return DEVICE_OK;
}

bool CAN_CheckFlag(CAN_t *can, uint32_t flag) {
  if (can == NULL) return false;
  return (can->recive_flag & flag) == flag;
}

int8_t CAN_ClearFlag(CAN_t *can, uint32_t flag) {
  if (can == NULL) return DEVICE_ERR_NULL;
  can->recive_flag &= ~flag;
  return DEVICE_OK;
}

