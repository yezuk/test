/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "gm6020.h"
#include "pid.h"
#include "dr16.h"
#include "attitude.h"
#include  "vofa.h"
#include "motor_control.h"
#include  "ws2812_h723.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
static PID_TypeDef spd_pid;   // 速度环
static PID_TypeDef pos_pid;   // 位置环
extern gm6020_t       m1;
extern gm6020_group_t g1;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for myTask02 */
osThreadId_t myTask02Handle;
const osThreadAttr_t myTask02_attributes = {
  .name = "myTask02",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for attitudeTask */
osThreadId_t attitudeTaskHandle;
const osThreadAttr_t attitudeTask_attributes = {
  .name = "attitudeTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for attitudeOutTask */
osThreadId_t attitudeOutTaskHandle;
const osThreadAttr_t attitudeOutTask_attributes = {
  .name = "attitudeOutTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartAttitudeTask(void *argument);
void StartAttitudeOutTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of myTask02 */
  myTask02Handle = osThreadNew(StartTask02, NULL, &myTask02_attributes);

  /* creation of attitudeTask */
  attitudeTaskHandle = osThreadNew(StartAttitudeTask, NULL, &attitudeTask_attributes);

  /* creation of attitudeOutTask */
  attitudeOutTaskHandle = osThreadNew(StartAttitudeOutTask, NULL, &attitudeOutTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
 uint32_t tick;
  motor_control_init();
  tick=osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
    // float angle = (float)m1.ecd * 6.2831853f / 8192.0f;  // 0~2π rad
    // float angle_target=3.14f; //弧度制90
    // float speed_target = PID_Calc(&pos_pid,angle_target, angle);
    // float curr = PID_Calc(&spd_pid, speed_target, (float)m1.speed_rpm);
    //
    // gm6020_set_current(&m1, curr);
    // gm6020_flush(&m1);
     motor_control_update();
     tick+=1u;
    osDelayUntil(tick);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the myTask02 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
  motor_status_t st;
  uint32_t tick;
  tick=osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
    motor_control_get_status(&st);
    switch (st.state)
    {
    case MOTOR_STATE_DISABLED:
      RGB_DISABLED();break;
    case MOTOR_STATE_RUN:
      RGB_RUN();break;
    case MOTOR_STATE_RC_LOST:
      RGB_RC_LOST();break;
    case MOTOR_STATE_FAULT:
      RGB_FAULT();break;
      default:
      ws2812_off();break;
    }
    // float target_rpm = 100.0f;                       //目标转速-----转每分钟
    // float curr = PID_Calc(&spd_pid, target_rpm, (float)m1.speed_rpm);
    //
    // gm6020_set_current(&m1, curr);
    // gm6020_flush(&m1);
    tick+=100u;
    osDelayUntil(tick);

  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartAttitudeTask */
/**
* @brief Function implementing the attitudeTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartAttitudeTask */
void StartAttitudeTask(void *argument)
{
  /* USER CODE BEGIN StartAttitudeTask */
  /* Infinite loop */
  uint32_t tick;

  (void)argument;

  attitude_init();
  tick = osKernelGetTickCount();
  for(;;)
  {
    attitude_update();
    tick += 1U;
    osDelayUntil(tick);//保持固定周期
  }
  /* USER CODE END StartAttitudeTask */
}

/* USER CODE BEGIN Header_StartAttitudeOutTask */
/**
* @brief Function implementing the attitudeOutTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartAttitudeOutTask */
void StartAttitudeOutTask(void *argument)
{
  /* USER CODE BEGIN StartAttitudeOutTask */
  /* Infinite loop */
  attitude_t att;
  uint32_t tick;
  motor_status_t st;
  tick = osKernelGetTickCount();//这样写可以精准控制频率
  for(;;)//姿态角和电机状态合并
  {
    attitude_get(&att);
    motor_control_get_status(&st);
    Vofa_FireWater("%.2f,%.2f,%.2f,%.1f,%.1f,%.3f,%d,%d,%d\r\n",
                   att.roll, att.pitch, att.yaw,
                   st.target_rpm, st.actual_rpm, st.current_cmd,
                   (int)st.rc_online, (int)st.motor_online, (int)st.state);
    tick += 10U;
    osDelayUntil(tick);
  }
  /* USER CODE END StartAttitudeOutTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

