/*
 * 模块简介：外设配置：DMA 时钟与中断
 * 职责：开启 DMA 控制器时钟，并设置已用 DMA Stream 的中断优先级和使能。
 * 输入与输出：DMA 用于串口与内存之间搬运数据；具体 Stream 的方向、通道和模式在串口 MSP 中配置。
 * 调用时机与链路：Board_Init 在串口初始化前调用；数据到达 DMA 中断后由 HAL 进一步分发回调。
 * 阅读要点：本模块不解析视觉文本，也不计算 PID；只为数据搬运提供基础设施。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    dma.c
  * @brief   This file provides code for the configuration
  *          of all the requested memory to memory DMA transfers.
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
#include "dma.h" /* 引入外设配置：DMA 时钟与中断的声明和类型；包含头文件本身不会执行函数。 */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure DMA                                                              */
/*----------------------------------------------------------------------------*/

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/**
  * Enable DMA controller clock
  */
void MX_DMA_Init(void) /* 开启 DMA 时钟并设置各数据流中断优先级及使能；下面是函数实现。 */
{ /* 开始开启 DMA 时钟并设置各数据流中断优先级及使能的函数体。 */

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE(); /* 开启 DMA1 的硬件时钟，允许访问该外设。 */
  __HAL_RCC_DMA2_CLK_ENABLE(); /* 开启 DMA2 的硬件时钟，允许访问该外设。 */

  /* DMA interrupt init */
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* DMA2_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
  HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* DMA2_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
  HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */

