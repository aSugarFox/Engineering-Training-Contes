/*
 * 模块简介：程序入口：连接应用层
 * 职责：完成 HAL 基础初始化和 168 MHz 系统时钟配置，然后启动应用并不断调用应用更新。
 * 输入与输出：main 不直接实现抓取和导航；这些动作由 Application 与各功能模块承担。
 * 调用时机与链路：复位启动代码调用 SystemInit 和 C 运行库后进入 main；while(1) 没有固定 10 ms 周期。
 * 阅读要点：TIM6 在后台周期触发编码器/轮速控制；UART/DMA 中断接收数据。
 * Error_Handler 是初始化失败后的停留点。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __MAIN_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
extern "C" { /* C++ 编译时让下面的函数保持 C 语言链接名称。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h" /* 引入STM32 HAL 类型、寄存器和外设接口；包含头文件本身不会执行函数。 */

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void); /* 初始化失败时停在错误处理循环；不会自行恢复任务；这里只声明接口，调用时才执行。 */

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

#endif /* __MAIN_H */ /* 结束这一组条件编译或头文件重复包含保护。 */
