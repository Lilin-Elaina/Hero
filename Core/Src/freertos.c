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
#include "ins.h"
#include "rc_dbus.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
volatile uint32_t g_heartbeat;
volatile uint32_t g_hal_tick;
volatile uint32_t g_rtos_tick;
volatile uint32_t g_control_tick;
volatile uint32_t g_stack_hwm;
volatile uint32_t g_heap_free;
volatile uint32_t g_heap_min;
volatile uint32_t g_period_max;
volatile uint32_t g_cycle_max;
volatile uint32_t g_late_max;
volatile uint32_t g_deadline_max;
volatile uint32_t g_resync;

/* P4 健康监测：monitorTask 每 10 ms 更新一次 */
volatile uint32_t g_monitor_tick;     /* 监测任务心跳，100 Hz */
volatile uint32_t g_health_faults;    /* 当前故障位图 */
volatile uint32_t g_fault_history;    /* 上电以来出现过的故障位 */
volatile uint32_t g_health_fault_cnt; /* 出现过故障的监测拍数 */
volatile uint8_t  g_health_level;     /* 0=正常 2=有故障 */
volatile uint32_t g_ctrl_age_ms;      /* 控制任务多少 ms 没推进 */
volatile uint32_t g_ins_age_ms;       /* INS_Sample 多少 ms 没推进 */
volatile uint32_t g_rc_age_ms;        /* DBUS 帧多少 ms 没推进 */
volatile uint32_t g_can2_tec_max;     /* CAN2 TEC 历史最大值 */
volatile uint32_t g_can2_rec_max;     /* CAN2 REC 历史最大值 */
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartDefaultTask(void *argument);
void StartControlTask(void *argument);


osThreadId_t controlTaskHandle;
const osThreadAttr_t controlTask_attributes = {
  .name = "controlTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

void StartMonitorTask(void *argument);

osThreadId_t monitorTaskHandle;
const osThreadAttr_t monitorTask_attributes = {
  .name = "monitorTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
   (void)xTask;
   (void)pcTaskName;
   taskDISABLE_INTERRUPTS();
   for( ;; ){}
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void)
{
   /* vApplicationMallocFailedHook() will only be called if
   configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
   function that will get called if a call to pvPortMalloc() fails.
   pvPortMalloc() is called internally by the kernel whenever a task, queue,
   timer or semaphore is created. It is also called by various parts of the
   demo application. If heap_1.c or heap_2.c are used, then the size of the
   heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
   FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
   to query the size of free heap space that remains (although it does not
   provide information on how the remaining heap might be fragmented). */
   taskDISABLE_INTERRUPTS();
   for( ;; ){}
  }
/* USER CODE END 5 */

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

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  controlTaskHandle = osThreadNew(StartControlTask, NULL, &controlTask_attributes);
  monitorTaskHandle = osThreadNew(StartMonitorTask, NULL, &monitorTask_attributes);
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
  (void)argument;
  for(;;)
  {
    g_heartbeat++;
    g_hal_tick  = HAL_GetTick();
    g_rtos_tick = osKernelGetTickCount();
    g_stack_hwm = uxTaskGetStackHighWaterMark(controlTaskHandle);
    g_heap_free = xPortGetFreeHeapSize();
    g_heap_min  = xPortGetMinimumEverFreeHeapSize();
    osDelay(500U);
  }
  /* USER CODE END StartDefaultTask */
}


/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void StartControlTask(void *argument)
{
  (void)argument;
  
   CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
   DWT->CYCCNT = 0;
   DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

   uint32_t last_wake = osKernelGetTickCount();
   uint32_t prev_wake_cyc = DWT->CYCCNT;  

   for(;;)
   {
     osStatus_t st = osDelayUntil(last_wake + 1u);
     uint32_t now_tick = osKernelGetTickCount();
     uint32_t wake_cyc  = DWT->CYCCNT;

     if(st != osOK)
     {
       g_resync++;
       last_wake = now_tick;
       prev_wake_cyc = wake_cyc;
       continue;
     }

     uint32_t period = wake_cyc - prev_wake_cyc;
     if(period > g_period_max)
     {
       g_period_max = period;
     }

    uint32_t late = (now_tick > (last_wake + 1u))
                  ? (now_tick - (last_wake + 1u)) : 0u;
    if(late > g_late_max)
    {
      g_late_max = late;
    }

    uint32_t t0 = DWT->CYCCNT;
    INS_Task();
    RC_Control_Task();
    uint32_t dt = DWT->CYCCNT - t0;  
    if(dt > g_cycle_max)
    {
      g_cycle_max = dt;
    }
    
    uint32_t deadline = late * (SystemCoreClock / 1000u) + dt;
    if(deadline > g_deadline_max)
    {
      g_deadline_max = deadline;
    }
   
    g_control_tick++;
    last_wake ++;
    prev_wake_cyc = wake_cyc;

   }
}

void StartMonitorTask(void *argument)
{
  (void)argument;

  uint32_t now = osKernelGetTickCount();
  uint32_t last_ctrl = g_control_tick;
  uint32_t last_ins  = INS_Sample;
  uint32_t last_rc   = RC_FrameCnt;
  uint32_t ctrl_change = now;
  uint32_t ins_change  = now;
  uint32_t rc_change   = now;
  uint32_t last_drop    = RC_RXDropCnt;
  uint32_t last_resync  = g_resync;
  uint32_t last_restart = RC_Can2RestartCnt;
  static uint8_t s_rc_ever_enabled = 0u;

  for (;;)
  {
    uint32_t faults = 0u;
    now = osKernelGetTickCount();

    if (g_control_tick != last_ctrl)
    {
      last_ctrl = g_control_tick;
      ctrl_change = now;
    }
    if (INS_Sample != last_ins)
    {
      last_ins = INS_Sample;
      ins_change = now;
    }
    if (RC_FrameCnt != last_rc)
    {
      last_rc = RC_FrameCnt;
      rc_change = now;
    }

    g_ctrl_age_ms = now - ctrl_change;
    g_ins_age_ms  = now - ins_change;
    g_rc_age_ms   = now - rc_change;

    if (g_ctrl_age_ms > 50u)  faults |= (1u << 0);  /* 控制任务停 */
    if (g_ins_age_ms > 50u)   faults |= (1u << 1);  /* INS 停 */
    if (RC_EnableState == 2u)
    {
      s_rc_ever_enabled = 1u;
    }
    if ((s_rc_ever_enabled != 0u) && (g_rc_age_ms > 500u))
    {
      faults |= (1u << 2);                           /* 使能过之后丢遥控 */
    }
    if ((RC_RXDropCnt != last_drop) || (g_resync != last_resync))
    {
      faults |= (1u << 3);                           /* DBUS 队列丢帧/控制重同步 */
    }
    if ((RC_Can2TEC >= 128u) || (RC_Can2REC >= 128u) ||
        ((RC_Can2CCCR & 1u) != 0u) ||
        (RC_Can2RestartCnt != last_restart))
    {
      faults |= (1u << 4);                           /* CAN2 错误/重启 */
    }

    if (RC_Can2TEC > g_can2_tec_max) g_can2_tec_max = RC_Can2TEC;
    if (RC_Can2REC > g_can2_rec_max) g_can2_rec_max = RC_Can2REC;

    g_health_faults = faults;
    if (faults != 0u)
    {
      g_fault_history |= faults;
      g_health_fault_cnt++;
      g_health_level = 2u;
    }
    else
    {
      g_health_level = 0u;
    }

    last_drop    = RC_RXDropCnt;
    last_resync  = g_resync;
    last_restart = RC_Can2RestartCnt;

    g_monitor_tick++;
    osDelay(10u);
  }
}
/* USER CODE END Application */

