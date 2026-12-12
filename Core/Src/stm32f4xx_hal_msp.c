/*
 * 模块简介：HAL 支持：基础系统资源
 * 职责：在 HAL_Init 时配置系统支持资源，如 SYSCFG/PWR 时钟和必要的底层选项。
 * 输入与输出：HAL 自动调用 MSP 钩子；定时器和串口专用 MSP 实现在 tim.c 和 usart.c。
 * 调用时机与链路：在主函数初始化早期执行，为后续外设初始化提供基础条件。
 * 阅读要点：这不是任务状态机，也不设置电机行驶速度；保持 CubeMX 的 USER CODE 区标记便于后续维护。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         stm32f4xx_hal_msp.c
  * @brief        This file provides code for the MSP Initialization
  *               and de-Initialization codes.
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
#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN Define */

/* USER CODE END Define */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN Macro */

/* USER CODE END Macro */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* External functions --------------------------------------------------------*/
/* USER CODE BEGIN ExternalFunctions */

/* USER CODE END ExternalFunctions */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */
/**
  * Initializes the Global MSP.
  */
void HAL_MspInit(void) /* 开启 HAL 所需的基础系统资源时钟；下面是函数实现。 */
{ /* 开始开启 HAL 所需的基础系统资源时钟的函数体。 */

  /* USER CODE BEGIN MspInit 0 */

  /* USER CODE END MspInit 0 */

  __HAL_RCC_SYSCFG_CLK_ENABLE(); /* 开启 SYSCFG 的硬件时钟，允许访问该外设。 */
  __HAL_RCC_PWR_CLK_ENABLE(); /* 开启 PWR 的硬件时钟，允许访问该外设。 */

  /* System interrupt init*/

  /* USER CODE BEGIN MspInit 1 */

  /* USER CODE END MspInit 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
