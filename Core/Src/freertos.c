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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "justfloat.h"
#include "uart_receive.h"
#include "vofa.h"
#include "string.h"
#include "Control_Init.h"
#include "Control_Cmd.h"
#include "Control_State.h"
#include "Motor_Can.h"
#include "Motor.h"
#include "LK_driver.h"
#include "Control_IK.h"
#include "Control_Motor.h"
#include "usart.h"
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
/* USER CODE END Variables */
osThreadId defaultTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void Vofa_Command_Handler(const char *key, float value)
{
    Cmd_Handle(key, value);
}
/* USER CODE END FunctionPrototypes */

void Task_Init(void const * argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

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
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, Task_Init, osPriorityNormal, 0, 1024);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_Task_Init */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_Task_Init */
__weak void Task_Init(void const * argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN Task_Init */
	JustFloat_Init(&huart10);
  UART_Receiver_Init(&huart10);
  Vofa_Init(Vofa_Command_Handler);
  UART_Receiver_Start();
  Control_Init();
  Motor_Init();      /* 注册三台电机 + 挂接收分发指针，必须在 CAN 启动前 */
  Motor_Can_init();
  xTaskCreate(Task_CAN,"TaskCAN",256,NULL,5,NULL);
  uint8_t rx_buffer[32];
  size_t rx_length;
  /* Infinite loop */
  for(;;)
  {
    rx_length = UART_Receiver_Read(rx_buffer,sizeof(rx_buffer),0);
    for (size_t i = 0; i < rx_length; i++)
    {
        Vofa_InputByte(rx_buffer[i]);
    }

    Motor_Poll();
    State_Poll();
    if (!JustFloat_IsBusy())
    {
        const AIM_POSE *tp = State_Target();
        float ch[22];
        ch[0] = tp->x;  ch[1] = tp->y;  ch[2] = tp->z;
        ch[3] = tp->theta;  ch[4] = tp->phi;  ch[5] = tp->alpha;
        ch[6] = (float)State_Get();
        ch[7] = (float)State_Level();

        AIM_POSE rp;
        Pose_UpdateReal(&rp);
        uint8_t ok = Inverse_K(tp);
        ch[8]  = (float)ok;
        ch[9]  = rp.x;  ch[10] = rp.y;  ch[11] = rp.z;
        ch[12] = rp.theta;  ch[13] = rp.phi;  ch[14] = rp.alpha;

        float pmin, pmax, zmin, zmax;
        IK_PhiWindow(tp->z, &pmin, &pmax);
        IK_ZWindow(tp->phi, &zmin, &zmax);
        ch[15] = pmin;  ch[16] = pmax;
        ch[17] = zmin;  ch[18] = zmax;

        ch[19] = (float)Arm_Motor[0].EncoderRaw;
        ch[20] = (float)Arm_Motor[1].EncoderRaw;
        ch[21] = (float)Arm_Motor[2].EncoderRaw;

        JustFloat_Send(ch, 22);
    }
    osDelay(1);
  }
  /* USER CODE END Task_Init */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* 任务栈溢出钩子：开了 configCHECK_FOR_STACK_OVERFLOW=2 后，
   任何任务栈越界都会进这里。停在死循环里，方便调试器看是哪个任务。 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

/* USER CODE END Application */
