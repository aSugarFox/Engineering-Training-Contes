/*
 * 模块简介：外设配置：定时器资源
 * 职责：配置 TIM1 电机 PWM、TIM2 舵机 PWM、TIM3/TIM4 编码器和 TIM6 控制中断。
 * 输入与输出：TIM1 的计数时钟为 168 MHz；APB1 上 TIM2/3/4/6 的定时器时钟为 84 MHz；
 * PSC/ARR 实际分频均要加 1。
 * 调用时机与链路：Board_Init 调用 MX_TIMx_Init 进行配置；各驱动调用 HAL_Start 接口才开始对应计数或输出。
 * 阅读要点：TIM1 为 20 kHz；TIM2 为 1 MHz 计数、20 ms 周期；TIM6 为 84 MHz/8400/100=100 Hz，即 10 ms。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.h
  * @brief   This file contains all the function prototypes for
  *          the tim.c file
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
#ifndef __TIM_H__ /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __TIM_H__ /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
extern "C" { /* C++ 编译时让下面的函数保持 C 语言链接名称。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

/* Includes ------------------------------------------------------------------*/
#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern TIM_HandleTypeDef htim1; /* 保存/定义TIM1 的 HAL 句柄，保存配置与运行状态。 */

extern TIM_HandleTypeDef htim2; /* 保存/定义TIM2 的 HAL 句柄，保存配置与运行状态。 */

extern TIM_HandleTypeDef htim3; /* 保存/定义TIM3 的 HAL 句柄，保存配置与运行状态。 */

extern TIM_HandleTypeDef htim4; /* 保存/定义TIM4 的 HAL 句柄，保存配置与运行状态。 */

extern TIM_HandleTypeDef htim6; /* 保存/定义TIM6 的 HAL 句柄，保存配置与运行状态。 */

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_TIM1_Init(void); /* 配置电机 PWM：168 MHz/(0+1)/(8399+1)=20 kHz；这里只声明接口，调用时才执行。 */
void MX_TIM2_Init(void); /* 配置舵机 PWM：84 MHz/84=1 MHz 计数，20000 计数为 20 ms；这里只声明接口，调用时才执行。 */
void MX_TIM3_Init(void); /* 配置左轮编码器：PC6/PC7 输入，16 位计数器；这里只声明接口，调用时才执行。 */
void MX_TIM4_Init(void); /* 配置右轮编码器：PD12/PD13 输入，16 位计数器；这里只声明接口，调用时才执行。 */
void MX_TIM6_Init(void); /* 配置 10 ms 控制节拍：84 MHz/8400/100=100 Hz；这里只声明接口，调用时才执行。 */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim); /* 配置 TIM1 电机与 TIM2 舵机的 PWM 输出复用引脚；这里只声明接口，调用时才执行。 */

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

#endif /* __TIM_H__ */ /* 结束这一组条件编译或头文件重复包含保护。 */

