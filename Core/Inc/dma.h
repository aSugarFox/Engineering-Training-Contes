/*
 * 模块简介：外设配置：DMA 时钟与中断
 * 职责：开启 DMA 控制器时钟，并设置已用 DMA Stream 的中断优先级和使能。
 * 输入与输出：DMA 用于串口与内存之间搬运数据；具体 Stream 的方向、通道和模式在串口 MSP 中配置。
 * 调用时机与链路：Board_Init 在串口初始化前调用；数据到达 DMA 中断后由 HAL 进一步分发回调。
 * 阅读要点：本模块不解析视觉文本，也不计算 PID；只为数据搬运提供基础设施。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    dma.h
  * @brief   This file contains all the function prototypes for
  *          the dma.c file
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
#ifndef __DMA_H__ /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __DMA_H__ /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
extern "C" { /* C++ 编译时让下面的函数保持 C 语言链接名称。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

/* Includes ------------------------------------------------------------------*/
#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */

/* DMA memory to memory transfer handles -------------------------------------*/

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_DMA_Init(void); /* 开启 DMA 时钟并设置各数据流中断优先级及使能；这里只声明接口，调用时才执行。 */

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

#endif /* __DMA_H__ */ /* 结束这一组条件编译或头文件重复包含保护。 */

