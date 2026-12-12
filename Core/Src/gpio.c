/*
 * 模块简介：外设配置：GPIO 初始状态
 * 职责：开启 GPIO 端口时钟，设置方向输出、辅助输出和初始电平，建立上电时的引脚状态。
 * 输入与输出：输入为工程接线配置；输出是引脚模式、电阻和电平设置，不包含导航或 PID 算法。
 * 调用时机与链路：Board_Init 最先调用；随后 Other_Init 会进一步配置按键/拨码，
 * 定时器和串口 MSP 配置复用引脚。
 * 阅读要点：普通输出、输入和外设复用是不同模式；电机方向由 Motor 在运行期间更新。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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
#include "gpio.h" /* 引入外设配置：GPIO 初始状态的声明和类型；包含头文件本身不会执行函数。 */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void) /* 开启 GPIO 时钟并设置普通引脚的初始电平与工作模式；下面是函数实现。 */
{ /* 开始开启 GPIO 时钟并设置普通引脚的初始电平与工作模式的函数体。 */

  GPIO_InitTypeDef GPIO_InitStruct = {0}; /* 保存/定义GPIO 模式、上下拉、速度和复用设置；初值来自 {0}。 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE(); /* 开启 GPIOE 的硬件时钟，允许访问该外设。 */
  __HAL_RCC_GPIOC_CLK_ENABLE(); /* 开启 GPIOC 的硬件时钟，允许访问该外设。 */
  __HAL_RCC_GPIOF_CLK_ENABLE(); /* 开启 GPIOF 的硬件时钟，允许访问该外设。 */
  __HAL_RCC_GPIOH_CLK_ENABLE(); /* 开启 GPIOH 的硬件时钟，允许访问该外设。 */
  __HAL_RCC_GPIOG_CLK_ENABLE(); /* 开启 GPIOG 的硬件时钟，允许访问该外设。 */
  __HAL_RCC_GPIOB_CLK_ENABLE(); /* 开启 GPIOB 的硬件时钟，允许访问该外设。 */
  __HAL_RCC_GPIOD_CLK_ENABLE(); /* 开启 GPIOD 的硬件时钟，允许访问该外设。 */
  __HAL_RCC_GPIOA_CLK_ENABLE(); /* 开启 GPIOA 的硬件时钟，允许访问该外设。 */

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, GPIO_PIN_RESET); /* 设置指定 GPIO 输出高/低电平。 */

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET); /* 设置指定 GPIO 输出高/低电平。 */

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_11, GPIO_PIN_RESET); /* 设置指定 GPIO 输出高/低电平。 */

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8, GPIO_PIN_RESET); /* 设置指定 GPIO 输出高/低电平。 */

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET); /* 设置指定 GPIO 输出高/低电平。 */

  /*Configure GPIO pin : PE2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_2。 */
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_OUTPUT_PP。 */
  GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_LOW。 */
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /*Configure GPIO pin : PE4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_4。 */
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_INPUT。 */
  GPIO_InitStruct.Pull = GPIO_PULLUP; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_PULLUP。 */
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_13。 */
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_INPUT。 */
  GPIO_InitStruct.Pull = GPIO_PULLUP; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_PULLUP。 */
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /*Configure GPIO pins : PF3 PF5 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_5; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_3|GPIO_PIN_5。 */
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_INPUT。 */
  GPIO_InitStruct.Pull = GPIO_PULLUP; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_PULLUP。 */
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /*Configure GPIO pins : PF11 PF13 PF15 */
  /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_11|GPIO_PIN_13|GPIO_PIN_15。 */
  GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_13|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_INPUT。 */
  GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /*Configure GPIO pin : PG1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_1。 */
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_INPUT。 */
  GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /*Configure GPIO pins : PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_15; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_14|GPIO_PIN_15。 */
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_OUTPUT_PP。 */
  GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_LOW。 */
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /*Configure GPIO pin : PD11 */
  GPIO_InitStruct.Pin = GPIO_PIN_11; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_11。 */
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_OUTPUT_PP。 */
  GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_LOW。 */
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /*Configure GPIO pins : PG5 PG6 PG7 PG8 */
  /*
   * 选择同一端口中需要配置的引脚，按位或可组合多个引脚；
   * 本行设置为 GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8。
   */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_OUTPUT_PP。 */
  GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_LOW。 */
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /*Configure GPIO pins : PC8 PC9 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_8|GPIO_PIN_9。 */
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_OUTPUT_PP。 */
  GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_LOW。 */
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /*Configure GPIO pin : PD3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_3。 */
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_IT_RISING。 */
  GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
