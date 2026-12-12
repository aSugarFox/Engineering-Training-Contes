/*
 * 模块简介：外设配置：串口与 DMA
 * 职责：配置串口波特率、收发格式、引脚复用、中断优先级，以及对应 DMA 通道。
 * 输入与输出：UART4 接陀螺仪、USART6 接视觉板、USART2 接无线调试；当前通信波特率为 115200。
 * 调用时机与链路：Board_Init 配置外设；Gyroscope/Vision Receiver/Debug 各自启动接收，
 * 配置 DMA 不等于已经使用 DMA 接收。
 * 阅读要点：USART2 调试命令实际使用字节接收中断；UART4 和 USART6 使用循环 DMA 接收；不要在这里改比赛速度。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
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
#include "usart.h" /* 引入外设配置：串口与 DMA的声明和类型；包含头文件本身不会执行函数。 */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

UART_HandleTypeDef huart4; /* 保存/定义串口 4 的 HAL 句柄，保存配置与运行状态。 */
UART_HandleTypeDef huart5; /* 保存/定义串口 5 的 HAL 句柄，保存配置与运行状态。 */
UART_HandleTypeDef huart1; /* 保存/定义串口 1 的 HAL 句柄，保存配置与运行状态。 */
UART_HandleTypeDef huart2; /* 保存/定义串口 2 的 HAL 句柄，保存配置与运行状态。 */
UART_HandleTypeDef huart3; /* 保存/定义串口 3 的 HAL 句柄，保存配置与运行状态。 */
UART_HandleTypeDef huart6; /* 保存/定义串口 6 的 HAL 句柄，保存配置与运行状态。 */
DMA_HandleTypeDef hdma_uart4_rx; /* 保存/定义uart4_rx 数据流的 HAL DMA 句柄。 */
DMA_HandleTypeDef hdma_usart2_rx; /* 保存/定义usart2_rx 数据流的 HAL DMA 句柄。 */
DMA_HandleTypeDef hdma_usart2_tx; /* 保存/定义usart2_tx 数据流的 HAL DMA 句柄。 */
DMA_HandleTypeDef hdma_usart6_rx; /* 保存/定义usart6_rx 数据流的 HAL DMA 句柄。 */
DMA_HandleTypeDef hdma_usart6_tx; /* 保存/定义usart6_tx 数据流的 HAL DMA 句柄。 */

/* UART4 init function */
void MX_UART4_Init(void) /* 配置连接陀螺仪的 UART4 串口；下面是函数实现。 */
{ /* 开始配置连接陀螺仪的 UART4 串口的函数体。 */

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4; /* 选择实际操作的硬件外设实例；本行设置为 UART4。 */
  huart4.Init.BaudRate = 115200; /* 串口每秒传输比特率；双方必须匹配；本行设置为 115200。 */
  huart4.Init.WordLength = UART_WORDLENGTH_8B; /* 每个串口数据字的数据位长度；本行设置为 UART_WORDLENGTH_8B。 */
  huart4.Init.StopBits = UART_STOPBITS_1; /* 每帧串口数据的停止位数；本行设置为 UART_STOPBITS_1。 */
  huart4.Init.Parity = UART_PARITY_NONE; /* 串口校验方式；本行设置为 UART_PARITY_NONE。 */
  huart4.Init.Mode = UART_MODE_TX_RX; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 UART_MODE_TX_RX。 */
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE; /* 硬件流控选择，NONE 表示不用 RTS/CTS；本行设置为 UART_HWCONTROL_NONE。 */
  huart4.Init.OverSampling = UART_OVERSAMPLING_16; /* UART 接收过采样倍数；本行设置为 UART_OVERSAMPLING_16。 */
  if (HAL_UART_Init(&huart4) != HAL_OK) /* 按句柄中的波特率和收发格式初始化串口；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
/* UART5 init function */
void MX_UART5_Init(void) /* 配置 UART5 基础通信参数，具体使用由上层决定；下面是函数实现。 */
{ /* 开始配置 UART5 基础通信参数，具体使用由上层决定的函数体。 */

  /* USER CODE BEGIN UART5_Init 0 */

  /* USER CODE END UART5_Init 0 */

  /* USER CODE BEGIN UART5_Init 1 */

  /* USER CODE END UART5_Init 1 */
  huart5.Instance = UART5; /* 选择实际操作的硬件外设实例；本行设置为 UART5。 */
  huart5.Init.BaudRate = 115200; /* 串口每秒传输比特率；双方必须匹配；本行设置为 115200。 */
  huart5.Init.WordLength = UART_WORDLENGTH_8B; /* 每个串口数据字的数据位长度；本行设置为 UART_WORDLENGTH_8B。 */
  huart5.Init.StopBits = UART_STOPBITS_1; /* 每帧串口数据的停止位数；本行设置为 UART_STOPBITS_1。 */
  huart5.Init.Parity = UART_PARITY_NONE; /* 串口校验方式；本行设置为 UART_PARITY_NONE。 */
  huart5.Init.Mode = UART_MODE_TX_RX; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 UART_MODE_TX_RX。 */
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE; /* 硬件流控选择，NONE 表示不用 RTS/CTS；本行设置为 UART_HWCONTROL_NONE。 */
  huart5.Init.OverSampling = UART_OVERSAMPLING_16; /* UART 接收过采样倍数；本行设置为 UART_OVERSAMPLING_16。 */
  if (HAL_UART_Init(&huart5) != HAL_OK) /* 按句柄中的波特率和收发格式初始化串口；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN UART5_Init 2 */

  /* USER CODE END UART5_Init 2 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
/* USART1 init function */

void MX_USART1_UART_Init(void) /* 配置 USART1 基础通信参数，具体使用由上层决定；下面是函数实现。 */
{ /* 开始配置 USART1 基础通信参数，具体使用由上层决定的函数体。 */

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1; /* 选择实际操作的硬件外设实例；本行设置为 USART1。 */
  huart1.Init.BaudRate = 115200; /* 串口每秒传输比特率；双方必须匹配；本行设置为 115200。 */
  huart1.Init.WordLength = UART_WORDLENGTH_8B; /* 每个串口数据字的数据位长度；本行设置为 UART_WORDLENGTH_8B。 */
  huart1.Init.StopBits = UART_STOPBITS_1; /* 每帧串口数据的停止位数；本行设置为 UART_STOPBITS_1。 */
  huart1.Init.Parity = UART_PARITY_NONE; /* 串口校验方式；本行设置为 UART_PARITY_NONE。 */
  huart1.Init.Mode = UART_MODE_TX_RX; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 UART_MODE_TX_RX。 */
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE; /* 硬件流控选择，NONE 表示不用 RTS/CTS；本行设置为 UART_HWCONTROL_NONE。 */
  huart1.Init.OverSampling = UART_OVERSAMPLING_16; /* UART 接收过采样倍数；本行设置为 UART_OVERSAMPLING_16。 */
  if (HAL_UART_Init(&huart1) != HAL_OK) /* 按句柄中的波特率和收发格式初始化串口；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
/* USART2 init function */

void MX_USART2_UART_Init(void) /* 配置无线调试用 USART2 串口；下面是函数实现。 */
{ /* 开始配置无线调试用 USART2 串口的函数体。 */

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2; /* 选择实际操作的硬件外设实例；本行设置为 USART2。 */
  huart2.Init.BaudRate = 115200; /* 串口每秒传输比特率；双方必须匹配；本行设置为 115200。 */
  huart2.Init.WordLength = UART_WORDLENGTH_8B; /* 每个串口数据字的数据位长度；本行设置为 UART_WORDLENGTH_8B。 */
  huart2.Init.StopBits = UART_STOPBITS_1; /* 每帧串口数据的停止位数；本行设置为 UART_STOPBITS_1。 */
  huart2.Init.Parity = UART_PARITY_NONE; /* 串口校验方式；本行设置为 UART_PARITY_NONE。 */
  huart2.Init.Mode = UART_MODE_TX_RX; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 UART_MODE_TX_RX。 */
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE; /* 硬件流控选择，NONE 表示不用 RTS/CTS；本行设置为 UART_HWCONTROL_NONE。 */
  huart2.Init.OverSampling = UART_OVERSAMPLING_16; /* UART 接收过采样倍数；本行设置为 UART_OVERSAMPLING_16。 */
  if (HAL_UART_Init(&huart2) != HAL_OK) /* 按句柄中的波特率和收发格式初始化串口；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
/* USART3 init function */

void MX_USART3_UART_Init(void) /* 配置 USART3 基础通信参数，具体使用由上层决定；下面是函数实现。 */
{ /* 开始配置 USART3 基础通信参数，具体使用由上层决定的函数体。 */

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3; /* 选择实际操作的硬件外设实例；本行设置为 USART3。 */
  huart3.Init.BaudRate = 115200; /* 串口每秒传输比特率；双方必须匹配；本行设置为 115200。 */
  huart3.Init.WordLength = UART_WORDLENGTH_8B; /* 每个串口数据字的数据位长度；本行设置为 UART_WORDLENGTH_8B。 */
  huart3.Init.StopBits = UART_STOPBITS_1; /* 每帧串口数据的停止位数；本行设置为 UART_STOPBITS_1。 */
  huart3.Init.Parity = UART_PARITY_NONE; /* 串口校验方式；本行设置为 UART_PARITY_NONE。 */
  huart3.Init.Mode = UART_MODE_TX_RX; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 UART_MODE_TX_RX。 */
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE; /* 硬件流控选择，NONE 表示不用 RTS/CTS；本行设置为 UART_HWCONTROL_NONE。 */
  huart3.Init.OverSampling = UART_OVERSAMPLING_16; /* UART 接收过采样倍数；本行设置为 UART_OVERSAMPLING_16。 */
  if (HAL_UART_Init(&huart3) != HAL_OK) /* 按句柄中的波特率和收发格式初始化串口；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
/* USART6 init function */

void MX_USART6_UART_Init(void) /* 配置视觉通信使用的 USART6 串口；下面是函数实现。 */
{ /* 开始配置视觉通信使用的 USART6 串口的函数体。 */

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6; /* 选择实际操作的硬件外设实例；本行设置为 USART6。 */
  huart6.Init.BaudRate = 115200; /* 串口每秒传输比特率；双方必须匹配；本行设置为 115200。 */
  huart6.Init.WordLength = UART_WORDLENGTH_8B; /* 每个串口数据字的数据位长度；本行设置为 UART_WORDLENGTH_8B。 */
  huart6.Init.StopBits = UART_STOPBITS_1; /* 每帧串口数据的停止位数；本行设置为 UART_STOPBITS_1。 */
  huart6.Init.Parity = UART_PARITY_NONE; /* 串口校验方式；本行设置为 UART_PARITY_NONE。 */
  huart6.Init.Mode = UART_MODE_TX_RX; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 UART_MODE_TX_RX。 */
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE; /* 硬件流控选择，NONE 表示不用 RTS/CTS；本行设置为 UART_HWCONTROL_NONE。 */
  huart6.Init.OverSampling = UART_OVERSAMPLING_16; /* UART 接收过采样倍数；本行设置为 UART_OVERSAMPLING_16。 */
  if (HAL_UART_Init(&huart6) != HAL_OK) /* 按句柄中的波特率和收发格式初始化串口；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle) /* 配置串口时钟、GPIO 复用、DMA 和中断；下面是函数实现。 */
{ /* 开始配置串口时钟、GPIO 复用、DMA 和中断的函数体。 */

  GPIO_InitTypeDef GPIO_InitStruct = {0}; /* 保存/定义GPIO 模式、上下拉、速度和复用设置；初值来自 {0}。 */
  if(uartHandle->Instance==UART4) /* 判断：Instance 等于 UART4；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN UART4_MspInit 0 */

  /* USER CODE END UART4_MspInit 0 */
    /* UART4 clock enable */
    __HAL_RCC_UART4_CLK_ENABLE(); /* 开启 UART4 的硬件时钟，允许访问该外设。 */

    __HAL_RCC_GPIOC_CLK_ENABLE(); /* 开启 GPIOC 的硬件时钟，允许访问该外设。 */
    /**UART4 GPIO Configuration
    PC10     ------> UART4_TX
    PC11     ------> UART4_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_10|GPIO_PIN_11。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_VERY_HIGH。 */
    GPIO_InitStruct.Alternate = GPIO_AF8_UART4; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF8_UART4。 */
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

    /* UART4 DMA Init */
    /* UART4_RX Init */
    hdma_uart4_rx.Instance = DMA1_Stream2; /* 选择实际操作的硬件外设实例；本行设置为 DMA1_Stream2。 */
    hdma_uart4_rx.Init.Channel = DMA_CHANNEL_4; /* DMA 数据通道映射，必须匹配所连接的外设请求；本行设置为 DMA_CHANNEL_4。 */
    hdma_uart4_rx.Init.Direction = DMA_PERIPH_TO_MEMORY; /* DMA 搬运方向：外设到内存或内存到外设；本行设置为 DMA_PERIPH_TO_MEMORY。 */
    hdma_uart4_rx.Init.PeriphInc = DMA_PINC_DISABLE; /* DMA 外设地址是否自动递增；串口数据寄存器地址通常固定；本行设置为 DMA_PINC_DISABLE。 */
    hdma_uart4_rx.Init.MemInc = DMA_MINC_ENABLE; /* DMA 内存地址是否递增；缓冲区需要逐字节推进；本行设置为 DMA_MINC_ENABLE。 */
    hdma_uart4_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE; /* DMA 外设侧每次传输的数据宽度；本行设置为 DMA_PDATAALIGN_BYTE。 */
    hdma_uart4_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE; /* DMA 内存侧每次传输的数据宽度；本行设置为 DMA_MDATAALIGN_BYTE。 */
    hdma_uart4_rx.Init.Mode = DMA_CIRCULAR; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 DMA_CIRCULAR。 */
    hdma_uart4_rx.Init.Priority = DMA_PRIORITY_HIGH; /* DMA 数据流优先级；本行设置为 DMA_PRIORITY_HIGH。 */
    hdma_uart4_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE; /* DMA FIFO 缓冲使能配置；本行设置为 DMA_FIFOMODE_DISABLE。 */
    if (HAL_DMA_Init(&hdma_uart4_rx) != HAL_OK) /* 按数据流句柄配置 DMA 方向、宽度、循环模式和优先级；根据 HAL 返回值判断是否成功并决定后续分支。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
      Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    __HAL_LINKDMA(uartHandle,hdmarx,hdma_uart4_rx); /* 把 DMA 句柄绑定到串口句柄，并设置反向 Parent 关联。 */

    /* UART4 interrupt Init */
    HAL_NVIC_SetPriority(UART4_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
    HAL_NVIC_EnableIRQ(UART4_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* USER CODE BEGIN UART4_MspInit 1 */

  /* USER CODE END UART4_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(uartHandle->Instance==UART5) /* 判断：Instance 等于 UART5；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN UART5_MspInit 0 */

  /* USER CODE END UART5_MspInit 0 */
    /* UART5 clock enable */
    __HAL_RCC_UART5_CLK_ENABLE(); /* 开启 UART5 的硬件时钟，允许访问该外设。 */

    __HAL_RCC_GPIOC_CLK_ENABLE(); /* 开启 GPIOC 的硬件时钟，允许访问该外设。 */
    __HAL_RCC_GPIOD_CLK_ENABLE(); /* 开启 GPIOD 的硬件时钟，允许访问该外设。 */
    /**UART5 GPIO Configuration
    PC12     ------> UART5_TX
    PD2     ------> UART5_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_12; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_12。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_VERY_HIGH。 */
    GPIO_InitStruct.Alternate = GPIO_AF8_UART5; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF8_UART5。 */
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

    GPIO_InitStruct.Pin = GPIO_PIN_2; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_2。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_VERY_HIGH。 */
    GPIO_InitStruct.Alternate = GPIO_AF8_UART5; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF8_UART5。 */
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

    /* UART5 interrupt Init */
    HAL_NVIC_SetPriority(UART5_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
    HAL_NVIC_EnableIRQ(UART5_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* USER CODE BEGIN UART5_MspInit 1 */

  /* USER CODE END UART5_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(uartHandle->Instance==USART1) /* 判断：Instance 等于 USART1；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE(); /* 开启 USART1 的硬件时钟，允许访问该外设。 */

    __HAL_RCC_GPIOA_CLK_ENABLE(); /* 开启 GPIOA 的硬件时钟，允许访问该外设。 */
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_9|GPIO_PIN_10。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_VERY_HIGH。 */
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF7_USART1。 */
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
    HAL_NVIC_EnableIRQ(USART1_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(uartHandle->Instance==USART2) /* 判断：Instance 等于 USART2；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN USART2_MspInit 0 */

  /* USER CODE END USART2_MspInit 0 */
    /* USART2 clock enable */
    __HAL_RCC_USART2_CLK_ENABLE(); /* 开启 USART2 的硬件时钟，允许访问该外设。 */

    __HAL_RCC_GPIOD_CLK_ENABLE(); /* 开启 GPIOD 的硬件时钟，允许访问该外设。 */
    /**USART2 GPIO Configuration
    PD5     ------> USART2_TX
    PD6     ------> USART2_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_5|GPIO_PIN_6。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_VERY_HIGH。 */
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF7_USART2。 */
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

    /* USART2 DMA Init */
    /* USART2_RX Init */
    hdma_usart2_rx.Instance = DMA1_Stream5; /* 选择实际操作的硬件外设实例；本行设置为 DMA1_Stream5。 */
    hdma_usart2_rx.Init.Channel = DMA_CHANNEL_4; /* DMA 数据通道映射，必须匹配所连接的外设请求；本行设置为 DMA_CHANNEL_4。 */
    hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY; /* DMA 搬运方向：外设到内存或内存到外设；本行设置为 DMA_PERIPH_TO_MEMORY。 */
    hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE; /* DMA 外设地址是否自动递增；串口数据寄存器地址通常固定；本行设置为 DMA_PINC_DISABLE。 */
    hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE; /* DMA 内存地址是否递增；缓冲区需要逐字节推进；本行设置为 DMA_MINC_ENABLE。 */
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE; /* DMA 外设侧每次传输的数据宽度；本行设置为 DMA_PDATAALIGN_BYTE。 */
    hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE; /* DMA 内存侧每次传输的数据宽度；本行设置为 DMA_MDATAALIGN_BYTE。 */
    hdma_usart2_rx.Init.Mode = DMA_CIRCULAR; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 DMA_CIRCULAR。 */
    hdma_usart2_rx.Init.Priority = DMA_PRIORITY_HIGH; /* DMA 数据流优先级；本行设置为 DMA_PRIORITY_HIGH。 */
    hdma_usart2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE; /* DMA FIFO 缓冲使能配置；本行设置为 DMA_FIFOMODE_DISABLE。 */
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) /* 按数据流句柄配置 DMA 方向、宽度、循环模式和优先级；根据 HAL 返回值判断是否成功并决定后续分支。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
      Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    __HAL_LINKDMA(uartHandle,hdmarx,hdma_usart2_rx); /* 把 DMA 句柄绑定到串口句柄，并设置反向 Parent 关联。 */

    /* USART2_TX Init */
    hdma_usart2_tx.Instance = DMA1_Stream6; /* 选择实际操作的硬件外设实例；本行设置为 DMA1_Stream6。 */
    hdma_usart2_tx.Init.Channel = DMA_CHANNEL_4; /* DMA 数据通道映射，必须匹配所连接的外设请求；本行设置为 DMA_CHANNEL_4。 */
    hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH; /* DMA 搬运方向：外设到内存或内存到外设；本行设置为 DMA_MEMORY_TO_PERIPH。 */
    hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE; /* DMA 外设地址是否自动递增；串口数据寄存器地址通常固定；本行设置为 DMA_PINC_DISABLE。 */
    hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE; /* DMA 内存地址是否递增；缓冲区需要逐字节推进；本行设置为 DMA_MINC_ENABLE。 */
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE; /* DMA 外设侧每次传输的数据宽度；本行设置为 DMA_PDATAALIGN_BYTE。 */
    hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE; /* DMA 内存侧每次传输的数据宽度；本行设置为 DMA_MDATAALIGN_BYTE。 */
    hdma_usart2_tx.Init.Mode = DMA_NORMAL; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 DMA_NORMAL。 */
    hdma_usart2_tx.Init.Priority = DMA_PRIORITY_LOW; /* DMA 数据流优先级；本行设置为 DMA_PRIORITY_LOW。 */
    hdma_usart2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE; /* DMA FIFO 缓冲使能配置；本行设置为 DMA_FIFOMODE_DISABLE。 */
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) /* 按数据流句柄配置 DMA 方向、宽度、循环模式和优先级；根据 HAL 返回值判断是否成功并决定后续分支。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
      Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    __HAL_LINKDMA(uartHandle,hdmatx,hdma_usart2_tx); /* 把 DMA 句柄绑定到串口句柄，并设置反向 Parent 关联。 */

    /* USART2 interrupt Init */
    HAL_NVIC_SetPriority(USART2_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
    HAL_NVIC_EnableIRQ(USART2_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* USER CODE BEGIN USART2_MspInit 1 */

  /* USER CODE END USART2_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(uartHandle->Instance==USART3) /* 判断：Instance 等于 USART3；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN USART3_MspInit 0 */

  /* USER CODE END USART3_MspInit 0 */
    /* USART3 clock enable */
    __HAL_RCC_USART3_CLK_ENABLE(); /* 开启 USART3 的硬件时钟，允许访问该外设。 */

    __HAL_RCC_GPIOD_CLK_ENABLE(); /* 开启 GPIOD 的硬件时钟，允许访问该外设。 */
    /**USART3 GPIO Configuration
    PD8     ------> USART3_TX
    PD9     ------> USART3_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_8|GPIO_PIN_9。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_VERY_HIGH。 */
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF7_USART3。 */
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

    /* USART3 interrupt Init */
    HAL_NVIC_SetPriority(USART3_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
    HAL_NVIC_EnableIRQ(USART3_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* USER CODE BEGIN USART3_MspInit 1 */

  /* USER CODE END USART3_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(uartHandle->Instance==USART6) /* 判断：Instance 等于 USART6；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN USART6_MspInit 0 */

  /* USER CODE END USART6_MspInit 0 */
    /* USART6 clock enable */
    __HAL_RCC_USART6_CLK_ENABLE(); /* 开启 USART6 的硬件时钟，允许访问该外设。 */

    __HAL_RCC_GPIOG_CLK_ENABLE(); /* 开启 GPIOG 的硬件时钟，允许访问该外设。 */
    /**USART6 GPIO Configuration
    PG9     ------> USART6_RX
    PG14     ------> USART6_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_14; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_9|GPIO_PIN_14。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_VERY_HIGH。 */
    GPIO_InitStruct.Alternate = GPIO_AF8_USART6; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF8_USART6。 */
    HAL_GPIO_Init(GPIOG, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

    /* USART6 DMA Init */
    /* USART6_RX Init */
    hdma_usart6_rx.Instance = DMA2_Stream1; /* 选择实际操作的硬件外设实例；本行设置为 DMA2_Stream1。 */
    hdma_usart6_rx.Init.Channel = DMA_CHANNEL_5; /* DMA 数据通道映射，必须匹配所连接的外设请求；本行设置为 DMA_CHANNEL_5。 */
    hdma_usart6_rx.Init.Direction = DMA_PERIPH_TO_MEMORY; /* DMA 搬运方向：外设到内存或内存到外设；本行设置为 DMA_PERIPH_TO_MEMORY。 */
    hdma_usart6_rx.Init.PeriphInc = DMA_PINC_DISABLE; /* DMA 外设地址是否自动递增；串口数据寄存器地址通常固定；本行设置为 DMA_PINC_DISABLE。 */
    hdma_usart6_rx.Init.MemInc = DMA_MINC_ENABLE; /* DMA 内存地址是否递增；缓冲区需要逐字节推进；本行设置为 DMA_MINC_ENABLE。 */
    hdma_usart6_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE; /* DMA 外设侧每次传输的数据宽度；本行设置为 DMA_PDATAALIGN_BYTE。 */
    hdma_usart6_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE; /* DMA 内存侧每次传输的数据宽度；本行设置为 DMA_MDATAALIGN_BYTE。 */
    hdma_usart6_rx.Init.Mode = DMA_CIRCULAR; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 DMA_CIRCULAR。 */
    hdma_usart6_rx.Init.Priority = DMA_PRIORITY_HIGH; /* DMA 数据流优先级；本行设置为 DMA_PRIORITY_HIGH。 */
    hdma_usart6_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE; /* DMA FIFO 缓冲使能配置；本行设置为 DMA_FIFOMODE_DISABLE。 */
    if (HAL_DMA_Init(&hdma_usart6_rx) != HAL_OK) /* 按数据流句柄配置 DMA 方向、宽度、循环模式和优先级；根据 HAL 返回值判断是否成功并决定后续分支。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
      Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    __HAL_LINKDMA(uartHandle,hdmarx,hdma_usart6_rx); /* 把 DMA 句柄绑定到串口句柄，并设置反向 Parent 关联。 */

    /* USART6_TX Init */
    hdma_usart6_tx.Instance = DMA2_Stream6; /* 选择实际操作的硬件外设实例；本行设置为 DMA2_Stream6。 */
    hdma_usart6_tx.Init.Channel = DMA_CHANNEL_5; /* DMA 数据通道映射，必须匹配所连接的外设请求；本行设置为 DMA_CHANNEL_5。 */
    hdma_usart6_tx.Init.Direction = DMA_MEMORY_TO_PERIPH; /* DMA 搬运方向：外设到内存或内存到外设；本行设置为 DMA_MEMORY_TO_PERIPH。 */
    hdma_usart6_tx.Init.PeriphInc = DMA_PINC_DISABLE; /* DMA 外设地址是否自动递增；串口数据寄存器地址通常固定；本行设置为 DMA_PINC_DISABLE。 */
    hdma_usart6_tx.Init.MemInc = DMA_MINC_ENABLE; /* DMA 内存地址是否递增；缓冲区需要逐字节推进；本行设置为 DMA_MINC_ENABLE。 */
    hdma_usart6_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE; /* DMA 外设侧每次传输的数据宽度；本行设置为 DMA_PDATAALIGN_BYTE。 */
    hdma_usart6_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE; /* DMA 内存侧每次传输的数据宽度；本行设置为 DMA_MDATAALIGN_BYTE。 */
    hdma_usart6_tx.Init.Mode = DMA_NORMAL; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 DMA_NORMAL。 */
    hdma_usart6_tx.Init.Priority = DMA_PRIORITY_LOW; /* DMA 数据流优先级；本行设置为 DMA_PRIORITY_LOW。 */
    hdma_usart6_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE; /* DMA FIFO 缓冲使能配置；本行设置为 DMA_FIFOMODE_DISABLE。 */
    if (HAL_DMA_Init(&hdma_usart6_tx) != HAL_OK) /* 按数据流句柄配置 DMA 方向、宽度、循环模式和优先级；根据 HAL 返回值判断是否成功并决定后续分支。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
      Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    __HAL_LINKDMA(uartHandle,hdmatx,hdma_usart6_tx); /* 把 DMA 句柄绑定到串口句柄，并设置反向 Parent 关联。 */

    /* USART6 interrupt Init */
    HAL_NVIC_SetPriority(USART6_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
    HAL_NVIC_EnableIRQ(USART6_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* USER CODE BEGIN USART6_MspInit 1 */

  /* USER CODE END USART6_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle) /* 关闭指定串口并释放 GPIO、DMA 和中断资源；下面是函数实现。 */
{ /* 开始关闭指定串口并释放 GPIO、DMA 和中断资源的函数体。 */

  if(uartHandle->Instance==UART4) /* 判断：Instance 等于 UART4；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN UART4_MspDeInit 0 */

  /* USER CODE END UART4_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_UART4_CLK_DISABLE(); /* 关闭 UART4 的硬件时钟。 */

    /**UART4 GPIO Configuration
    PC10     ------> UART4_TX
    PC11     ------> UART4_RX
    */
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_10|GPIO_PIN_11); /* 释放指定 GPIO 的外设配置。 */

    /* UART4 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmarx); /* 关闭并释放对应 DMA 数据流的配置。 */

    /* UART4 interrupt Deinit */
    HAL_NVIC_DisableIRQ(UART4_IRQn); /* 在 NVIC 中禁止该硬件中断进入 CPU。 */
  /* USER CODE BEGIN UART4_MspDeInit 1 */

  /* USER CODE END UART4_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(uartHandle->Instance==UART5) /* 判断：Instance 等于 UART5；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN UART5_MspDeInit 0 */

  /* USER CODE END UART5_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_UART5_CLK_DISABLE(); /* 关闭 UART5 的硬件时钟。 */

    /**UART5 GPIO Configuration
    PC12     ------> UART5_TX
    PD2     ------> UART5_RX
    */
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_12); /* 释放指定 GPIO 的外设配置。 */

    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_2); /* 释放指定 GPIO 的外设配置。 */

    /* UART5 interrupt Deinit */
    HAL_NVIC_DisableIRQ(UART5_IRQn); /* 在 NVIC 中禁止该硬件中断进入 CPU。 */
  /* USER CODE BEGIN UART5_MspDeInit 1 */

  /* USER CODE END UART5_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(uartHandle->Instance==USART1) /* 判断：Instance 等于 USART1；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE(); /* 关闭 USART1 的硬件时钟。 */

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10); /* 释放指定 GPIO 的外设配置。 */

    /* USART1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART1_IRQn); /* 在 NVIC 中禁止该硬件中断进入 CPU。 */
  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(uartHandle->Instance==USART2) /* 判断：Instance 等于 USART2；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN USART2_MspDeInit 0 */

  /* USER CODE END USART2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART2_CLK_DISABLE(); /* 关闭 USART2 的硬件时钟。 */

    /**USART2 GPIO Configuration
    PD5     ------> USART2_TX
    PD6     ------> USART2_RX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_5|GPIO_PIN_6); /* 释放指定 GPIO 的外设配置。 */

    /* USART2 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmarx); /* 关闭并释放对应 DMA 数据流的配置。 */
    HAL_DMA_DeInit(uartHandle->hdmatx); /* 关闭并释放对应 DMA 数据流的配置。 */

    /* USART2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART2_IRQn); /* 在 NVIC 中禁止该硬件中断进入 CPU。 */
  /* USER CODE BEGIN USART2_MspDeInit 1 */

  /* USER CODE END USART2_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(uartHandle->Instance==USART3) /* 判断：Instance 等于 USART3；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN USART3_MspDeInit 0 */

  /* USER CODE END USART3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART3_CLK_DISABLE(); /* 关闭 USART3 的硬件时钟。 */

    /**USART3 GPIO Configuration
    PD8     ------> USART3_TX
    PD9     ------> USART3_RX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_8|GPIO_PIN_9); /* 释放指定 GPIO 的外设配置。 */

    /* USART3 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART3_IRQn); /* 在 NVIC 中禁止该硬件中断进入 CPU。 */
  /* USER CODE BEGIN USART3_MspDeInit 1 */

  /* USER CODE END USART3_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(uartHandle->Instance==USART6) /* 判断：Instance 等于 USART6；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN USART6_MspDeInit 0 */

  /* USER CODE END USART6_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART6_CLK_DISABLE(); /* 关闭 USART6 的硬件时钟。 */

    /**USART6 GPIO Configuration
    PG9     ------> USART6_RX
    PG14     ------> USART6_TX
    */
    HAL_GPIO_DeInit(GPIOG, GPIO_PIN_9|GPIO_PIN_14); /* 释放指定 GPIO 的外设配置。 */

    /* USART6 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmarx); /* 关闭并释放对应 DMA 数据流的配置。 */
    HAL_DMA_DeInit(uartHandle->hdmatx); /* 关闭并释放对应 DMA 数据流的配置。 */

    /* USART6 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART6_IRQn); /* 在 NVIC 中禁止该硬件中断进入 CPU。 */
  /* USER CODE BEGIN USART6_MspDeInit 1 */

  /* USER CODE END USART6_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

