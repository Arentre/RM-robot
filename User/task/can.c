/*
  CAN总线数据处理

  处理CAN总线收到的电机电容数据。
*/

/* Includes ----------------------------------------------------------------- */
#include "device/can.h"

#include "task/user_task.h"

/* Private typedef ---------------------------------------------------------- */
/* Private define ----------------------------------------------------------- */
/* Private macro ------------------------------------------------------------ */
/* Private variables -------------------------------------------------------- */

#define CAN_RX_BUDGET_PER_TICK (16U)
#define GIMBAL_OUTPUT_TIMEOUT_MS (50U)
#define GIMBAL_CAN_PERIOD_MS (2U)
#define CAN_RECOVERY_IDLE_MS (500U)
#define CAN_ALL_TX_ABORT (CAN_TSR_ABRQ0 | CAN_TSR_ABRQ1 | CAN_TSR_ABRQ2)

GimbalCANTxHealth_t gimbal_can_tx_health[CAN_MOTOR_GIMBAL_NUM];
volatile uint32_t gimbal_can_output_age_ms;
volatile uint8_t can_recovery_state[BSP_CAN_NUM];
volatile uint32_t can_bus_off_count[BSP_CAN_NUM];
volatile uint32_t can_tx_expired_count[BSP_CAN_NUM];

static volatile uint32_t bus_off_irq_seq[BSP_CAN_NUM];
static volatile uint32_t bus_off_irq_esr[BSP_CAN_NUM];
static uint32_t bus_off_seen[BSP_CAN_NUM];
static uint32_t mailbox_tick[BSP_CAN_NUM][3];
static uint8_t mailbox_tracked[BSP_CAN_NUM];

static uint8_t CAN_ControlsIdle(void) {
  return !rc_link_online && !gimbal_serial_control_active && !gimbal_test_enable;
}

/* 只使能 bus-off 错误通知。硬件可能在任务下一次运行前恢复，因此在中断中取消旧帧。 */
static void CAN_BusOffIrq(BSP_CAN_t bus, CAN_TypeDef *regs) {
  if (regs->MSR & CAN_MSR_ERRI) {
    bus_off_irq_esr[bus] = regs->ESR;
    regs->TSR = CAN_ALL_TX_ABORT;
    bus_off_irq_seq[bus]++;
    regs->MSR = CAN_MSR_ERRI;
  }
}

void CAN1_SCE_IRQHandler(void) { CAN_BusOffIrq(BSP_CAN_1, CAN1); }
void CAN2_SCE_IRQHandler(void) { CAN_BusOffIrq(BSP_CAN_2, CAN2); }

static uint8_t CAN_BusBlocked(BSP_CAN_t bus, const CAN_HandleTypeDef *handle) {
  return can_recovery_state[bus] != CAN_RECOVERY_READY ||
      bus_off_seen[bus] != bus_off_irq_seq[bus] ||
      (handle->Instance->ESR & CAN_ESR_BOFF) != 0U;
}

static uint8_t CAN_UpdateRecovery(BSP_CAN_t bus, CAN_HandleTypeDef *handle,
                                  uint8_t idle) {
  CAN_TypeDef *regs = handle->Instance;
  const uint32_t irq_seq = bus_off_irq_seq[bus];
  const uint8_t off = (regs->ESR & CAN_ESR_BOFF) != 0U;
  if (irq_seq != bus_off_seen[bus] ||
      (off && can_recovery_state[bus] != CAN_RECOVERY_BUS_OFF)) {
    can_bus_off_count[bus] += irq_seq != bus_off_seen[bus] ?
        irq_seq - bus_off_seen[bus] : 1U;
    bus_off_seen[bus] = irq_seq;
    can_recovery_state[bus] = CAN_RECOVERY_BUS_OFF;
    regs->TSR = CAN_ALL_TX_ABORT;
    mailbox_tracked[bus] = 0U;
    return 0U;
  }
  if (can_recovery_state[bus] != CAN_RECOVERY_READY && !off &&
      HAL_CAN_GetTxMailboxesFreeLevel(handle) == 3U) {
    if (idle) {
      can_recovery_state[bus] = CAN_RECOVERY_READY;
      return 1U;
    }
    can_recovery_state[bus] = CAN_RECOVERY_WAIT_DISARM;
  }
  return 0U;
}

/* 电流指令只允许在一个控制周期内自动重传，逾期让位给新指令。 */
static void CAN_ExpireMailboxes(BSP_CAN_t bus, CAN_HandleTypeDef *handle,
                                uint32_t now, uint32_t max_age) {
  const uint32_t free = (handle->Instance->TSR >> CAN_TSR_TME0_Pos) & 7U;
  mailbox_tracked[bus] &= (uint8_t)~free;
  uint32_t abort = 0U;
  for (uint8_t i = 0; i < 3U; ++i) {
    if ((mailbox_tracked[bus] & (1U << i)) &&
        (uint32_t)(now - mailbox_tick[bus][i]) >= max_age) {
      abort |= CAN_TSR_ABRQ0 << (i * 8U);
      mailbox_tracked[bus] &= (uint8_t)~(1U << i);
      can_tx_expired_count[bus]++;
    }
  }
  if (abort) handle->Instance->TSR = abort;
}

static void CAN_TrackMailbox(BSP_CAN_t bus, uint32_t mailbox, uint32_t now) {
  for (uint8_t i = 0; i < 3U; ++i) {
    if (mailbox == (1U << i)) {
      mailbox_tick[bus][i] = now;
      mailbox_tracked[bus] |= (uint8_t)mailbox;
      return;
    }
  }
}

uint8_t CAN_GimbalWorstTxAxis(uint32_t now, uint8_t pitch_enabled) {
  if (pitch_enabled == 0U) return CAN_MOTOR_GIMBAL_YAW;
  const GimbalCANTxHealth_t *yaw = &gimbal_can_tx_health[CAN_MOTOR_GIMBAL_YAW];
  const GimbalCANTxHealth_t *pit = &gimbal_can_tx_health[CAN_MOTOR_GIMBAL_PIT];
  const uint8_t yaw_off = yaw->bus_blocked != 0U;
  const uint8_t pit_off = pit->bus_blocked != 0U;
  if (yaw_off != pit_off) return pit_off ? CAN_MOTOR_GIMBAL_PIT : CAN_MOTOR_GIMBAL_YAW;
  return (uint32_t)(now - pit->last_success_tick) >
                 (uint32_t)(now - yaw->last_success_tick)
             ? CAN_MOTOR_GIMBAL_PIT : CAN_MOTOR_GIMBAL_YAW;
}

#ifdef DEBUG
CAN_t can;
CAN_Output_t can_out;
CAN_RawRx_t can_rx;
#else
static CAN_t can;
static CAN_Output_t can_out;
static CAN_RawRx_t can_rx;
#endif

/* Private function --------------------------------------------------------- */
/* Exported functions ------------------------------------------------------- */
void Task_Can(void *argument) {
  (void)argument;
  const uint32_t delay_tick = osKernelGetTickFreq() / TASK_FREQ_CAN;
  const uint32_t gimbal_period_ticks =
      (GIMBAL_CAN_PERIOD_MS * osKernelGetTickFreq() + 999U) / 1000U;
  const uint32_t recovery_idle_ticks =
      (CAN_RECOVERY_IDLE_MS * osKernelGetTickFreq() + 999U) / 1000U;

  /* Device Setup */
  if (CAN_Init(&can, &task_runtime.cfg.robot_param->can) != DEVICE_OK) {
    osThreadExit();
    return;
  }

  uint32_t tick = osKernelGetTickCount(); /* 控制任务运行频率的计时 */
  uint32_t gimbal_output_tick = tick;
  uint32_t idle_since = tick;
  uint8_t controls_were_idle = 0U;
  uint32_t last_attempt[CAN_MOTOR_GIMBAL_NUM] = {
      tick - gimbal_period_ticks, tick - gimbal_period_ticks};
  uint8_t queued_nonzero[CAN_MOTOR_GIMBAL_NUM] = {0U};
  CAN_HandleTypeDef *buses[BSP_CAN_NUM] = {
      BSP_CAN_GetHandle(BSP_CAN_1), BSP_CAN_GetHandle(BSP_CAN_2)};
  for (BSP_CAN_t bus = BSP_CAN_1; bus < BSP_CAN_NUM; ++bus) {
    const IRQn_Type irq = bus == BSP_CAN_1 ? CAN1_SCE_IRQn : CAN2_SCE_IRQn;
    HAL_NVIC_SetPriority(irq, 5U, 0U);
    HAL_CAN_ActivateNotification(buses[bus], CAN_IT_BUSOFF | CAN_IT_ERROR);
    HAL_NVIC_EnableIRQ(irq);
  }
  const BSP_CAN_t gimbal_bus[CAN_MOTOR_GIMBAL_NUM] = {
      can.param->gimbal_yaw, can.param->gimbal_pitch};
  const CAN_MotorGroup_t gimbal_group[CAN_MOTOR_GIMBAL_NUM] = {
      CAN_MOTOR_GROUT_GIMBAL1, CAN_MOTOR_GROUT_GIMBAL2};
  /* Task Setup */
  while (1) {
#ifdef DEBUG
    task_runtime.stack_water_mark.can = osThreadGetStackSpace(osThreadGetId());
#endif
    tick += delay_tick; /* 计算下一个唤醒时刻 */
    /* 限制每拍接收处理量，避免连续反馈推迟电机指令发送。 */
    for (uint32_t i = 0U; i < CAN_RX_BUDGET_PER_TICK; i++) {
      if (osMessageQueueGet(can.msgq_raw, &can_rx, 0, 0) != osOK) break;
      CAN_StoreMsg(&can, &can_rx);
    }
    osMessageQueueReset(task_runtime.msgq.can.feedback.chassis);
    osMessageQueuePut(task_runtime.msgq.can.feedback.chassis, &can, 0, 0);

    osMessageQueueReset(task_runtime.msgq.can.feedback.gimbal);
    osMessageQueuePut(task_runtime.msgq.can.feedback.gimbal, &can, 0, 0);

    osMessageQueueReset(task_runtime.msgq.can.feedback.shoot);
    osMessageQueuePut(task_runtime.msgq.can.feedback.shoot, &can, 0, 0);

    /* 队列可能积有两拍，始终保留最新控制指令。 */
    CAN_GimbalOutput_t next_gimbal_output;
    const uint32_t now = osKernelGetTickCount();
    const uint8_t controls_idle = CAN_ControlsIdle();
    if (!controls_idle || !controls_were_idle) idle_since = now;
    controls_were_idle = controls_idle;
    const uint8_t recovery_idle = controls_idle &&
        (uint32_t)(now - idle_since) >= recovery_idle_ticks;
    uint8_t recovered[BSP_CAN_NUM];
    for (BSP_CAN_t bus = BSP_CAN_1; bus < BSP_CAN_NUM; ++bus) {
      recovered[bus] = CAN_UpdateRecovery(bus, buses[bus], recovery_idle);
      CAN_ExpireMailboxes(bus, buses[bus], now, gimbal_period_ticks);
    }
    const uint32_t queued = osMessageQueueGetCount(task_runtime.msgq.can.output.gimbal);
    for (uint32_t n = 0U; n < queued; ++n) {
      if (osMessageQueueGet(task_runtime.msgq.can.output.gimbal,
                            &next_gimbal_output, 0, 0) != osOK) break;
      can_out.gimbal = next_gimbal_output;
      gimbal_output_tick = now;
    }
    gimbal_can_output_age_ms =
        (uint32_t)(now - gimbal_output_tick) * 1000U /
        osKernelGetTickFreq();
    if (gimbal_can_output_age_ms > GIMBAL_OUTPUT_TIMEOUT_MS) {
      can_out.gimbal.named.yaw = 0.0f;
      can_out.gimbal.named.pit = 0.0f;
    }
    for (uint8_t i = 0U; i < CAN_MOTOR_GIMBAL_NUM; ++i) {
      const BSP_CAN_t bus = gimbal_bus[i];
      CAN_HandleTypeDef *handle = buses[bus];
      GimbalCANTxHealth_t *health = &gimbal_can_tx_health[i];
      health->tx_status_register = handle->Instance->TSR;
      const uint32_t live_esr = handle->Instance->ESR;
      health->bus_esr = can_recovery_state[bus] == CAN_RECOVERY_READY ||
          (live_esr & CAN_ESR_BOFF) ? live_esr : bus_off_irq_esr[bus];
      const uint32_t free_mailboxes = HAL_CAN_GetTxMailboxesFreeLevel(handle);
      health->free_mailboxes = free_mailboxes;
      float *command = i == CAN_MOTOR_GIMBAL_YAW ?
          &can_out.gimbal.named.yaw : &can_out.gimbal.named.pit;
      health->bus_blocked = CAN_BusBlocked(bus, handle);
      if (health->bus_blocked) {
        *command = 0.0f;
        continue;
      }
      if (recovered[bus]) *command = 0.0f;
      const uint8_t stopping = recovered[bus] ||
          (queued_nonzero[i] && *command == 0.0f);
      if (!stopping && (uint32_t)(now - last_attempt[i]) < gimbal_period_ticks)
        continue;
      last_attempt[i] = now;
      /* 正常发送为其他帧留一个邮箱；归零可以使用最后一个空邮箱。 */
      if (free_mailboxes < (stopping ? 1U : 2U)) {
        health->deferred_count++;
        continue;
      }
      if (CAN_Motor_Control(gimbal_group[i], &can_out, &can) == DEVICE_OK) {
        health->last_enqueued_output = *command;
        health->last_success_tick = now;
        health->success_count++;
        queued_nonzero[i] = *command != 0.0f;
        CAN_TrackMailbox(bus, can.mailbox.gimbal[i], now);
      } else {
        health->failure_count++;
      }
    }

    const uint8_t chassis_updated = osMessageQueueGet(
        task_runtime.msgq.can.output.chassis, &can_out.chassis, 0, 0) == osOK;
    if (recovered[can.param->chassis]) {
      osMessageQueueReset(task_runtime.msgq.can.output.chassis);
      can_out.chassis = (CAN_ChassisOutput_t){0};
    }
    if ((chassis_updated || recovered[can.param->chassis]) &&
        !CAN_BusBlocked(can.param->chassis, buses[can.param->chassis]) &&
        CAN_Motor_Control(CAN_MOTOR_GROUT_CHASSIS, &can_out, &can) == DEVICE_OK)
      CAN_TrackMailbox(can.param->chassis, can.mailbox.chassis, now);

    const uint8_t shoot_updated = osMessageQueueGet(
        task_runtime.msgq.can.output.shoot, &can_out.shoot, 0, 0) == osOK;
    if (recovered[can.param->shoot]) {
      osMessageQueueReset(task_runtime.msgq.can.output.shoot);
      can_out.shoot = (CAN_ShootOutput_t){0};
    }
    if (shoot_updated && !recovered[can.param->shoot] &&
        !CAN_BusBlocked(can.param->shoot, buses[can.param->shoot]) &&
        CAN_Motor_Control(CAN_MOTOR_GROUT_SHOOT1, &can_out, &can) == DEVICE_OK)
      CAN_TrackMailbox(can.param->shoot, can.mailbox.shoot, now);

    /* 任务超时时从当前时刻重新排周期，避免连续补发过期节拍。 */
    const uint32_t end = osKernelGetTickCount();
    if ((int32_t)(tick - end) <= 0) tick = end + delay_tick;
    osDelayUntil(tick);
  }
}
