/*
 * 模块简介：外设配置：串口与 DMA
 * 职责：配置串口波特率、收发格式、引脚复用、中断优先级，以及对应 DMA 通道。
 * 输入与输出：UART4 接陀螺仪、USART6 接视觉板、USART2 接无线调试；当前通信波特率为 115200。
 * 调用时机与链路：Board_Init 配置外设；Gyroscope/Vision Receiver/Debug 各自启动接收，
 * 配置 DMA 不等于已经使用 DMA 接收。
 * 阅读要点：USART2 调试命令实际使用字节接收中断；UART4 和 USART6 使用循环 DMA 接收；不要在这里改比赛速度。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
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
#ifndef __USART_H__ /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __USART_H__ /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
extern "C" { /* C++ 编译时让下面的函数保持 C 语言链接名称。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

/* Includes ------------------------------------------------------------------*/
#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern UART_HandleTypeDef huart4; /* 保存/定义串口 4 的 HAL 句柄，保存配置与运行状态。 */

extern UART_HandleTypeDef huart5; /* 保存/定义串口 5 的 HAL 句柄，保存配置与运行状态。 */

extern UART_HandleTypeDef huart1; /* 保存/定义串口 1 的 HAL 句柄，保存配置与运行状态。 */

extern UART_HandleTypeDef huart2; /* 保存/定义串口 2 的 HAL 句柄，保存配置与运行状态。 */

extern UART_HandleTypeDef huart3; /* 保存/定义串口 3 的 HAL 句柄，保存配置与运行状态。 */

extern UART_HandleTypeDef huart6; /* 保存/定义串口 6 的 HAL 句柄，保存配置与运行状态。 */

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_UART4_Init(void); /* 配置连接陀螺仪的 UART4 串口；这里只声明接口，调用时才执行。 */
void MX_UART5_Init(void); /* 配置 UART5 基础通信参数，具体使用由上层决定；这里只声明接口，调用时才执行。 */
void MX_USART1_UART_Init(void); /* 配置 USART1 基础通信参数，具体使用由上层决定；这里只声明接口，调用时才执行。 */
void MX_USART2_UART_Init(void); /* 配置无线调试用 USART2 串口；这里只声明接口，调用时才执行。 */
void MX_USART3_UART_Init(void); /* 配置 USART3 基础通信参数，具体使用由上层决定；这里只声明接口，调用时才执行。 */
void MX_USART6_UART_Init(void); /* 配置视觉通信使用的 USART6 串口；这里只声明接口，调用时才执行。 */

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

#endif /* __USART_H__ */ /* 结束这一组条件编译或头文件重复包含保护。 */

