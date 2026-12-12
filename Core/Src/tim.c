/*
 * 模块简介：外设配置：定时器资源
 * 职责：配置 TIM1 电机 PWM、TIM2 舵机 PWM、TIM3/TIM4 编码器和 TIM6 控制中断。
 * 输入与输出：TIM1 的计数时钟为 168 MHz；APB1 上 TIM2/3/4/6 的定时器时钟为 84 MHz；
 * PSC/ARR 实际分频均要加 1。
 * 调用时机与链路：Board_Init 调用 MX_TIMx_Init 进行配置；各驱动调用 HAL_Start 接口才开始对应计数或输出。
 * 阅读要点：TIM1 为 20 kHz；TIM2 为 1 MHz 计数、20 ms 周期；TIM6 为 84 MHz/8400/100=100 Hz，即 10 ms。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   This file provides code for the configuration
  *          of the TIM instances.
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
#include "tim.h" /* 引入外设配置：定时器资源的声明和类型；包含头文件本身不会执行函数。 */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

TIM_HandleTypeDef htim1; /* 保存/定义TIM1 的 HAL 句柄，保存配置与运行状态。 */
TIM_HandleTypeDef htim2; /* 保存/定义TIM2 的 HAL 句柄，保存配置与运行状态。 */
TIM_HandleTypeDef htim3; /* 保存/定义TIM3 的 HAL 句柄，保存配置与运行状态。 */
TIM_HandleTypeDef htim4; /* 保存/定义TIM4 的 HAL 句柄，保存配置与运行状态。 */
TIM_HandleTypeDef htim6; /* 保存/定义TIM6 的 HAL 句柄，保存配置与运行状态。 */

/* TIM1 init function */
void MX_TIM1_Init(void) /* 配置电机 PWM：168 MHz/(0+1)/(8399+1)=20 kHz；下面是函数实现。 */
{ /* 开始配置电机 PWM：168 MHz/(0+1)/(8399+1)=20 kHz的函数体。 */

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0}; /* 保存/定义定时器计数时钟源配置；初值来自 {0}。 */
  TIM_MasterConfigTypeDef sMasterConfig = {0}; /* 保存/定义定时器主模式与触发输出配置；初值来自 {0}。 */
  TIM_OC_InitTypeDef sConfigOC = {0}; /* 保存/定义PWM 输出比较通道配置；初值来自 {0}。 */
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0}; /* 保存/定义高级定时器刹车、死区和主输出配置；初值来自 {0}。 */

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1; /* 选择实际操作的硬件外设实例；本行设置为 TIM1。 */
  htim1.Init.Prescaler = 0; /* 预分频寄存器 PSC，实际分频系数为该值加 1；本行设置为 0。 */
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP; /* 计数方向；向上计数时从 0 数到 ARR；本行设置为 TIM_COUNTERMODE_UP。 */
  htim1.Init.Period = 8399; /* 自动重装载 ARR，实际周期含 ARR+1 个计数；本行设置为 8399。 */
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1; /* 定时器内部采样/死区时钟分频配置，不等同于 PSC；本行设置为 TIM_CLOCKDIVISION_DIV1。 */
  htim1.Init.RepetitionCounter = 0; /* 高级定时器重复计数设置，影响更新事件频率；本行设置为 0。 */
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE; /* 是否缓存 ARR 并在更新事件时统一生效；本行设置为 TIM_AUTORELOAD_PRELOAD_ENABLE。 */
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK) /* 把计数方向、预分频和周期配置写入定时器；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL; /* 选择定时器计数的时钟来源；本行设置为 TIM_CLOCKSOURCE_INTERNAL。 */
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) /* 设置定时器计数时钟来源；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) /* 初始化定时器的 PWM 功能；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET; /* 选择定时器输出给其他外设的触发信号；本行设置为 TIM_TRGO_RESET。 */
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE; /* 配置定时器主从同步功能；本行设置为 TIM_MASTERSLAVEMODE_DISABLE。 */
  /* 设置定时器触发输出及主从同步关系；根据 HAL 返回值判断是否成功并决定后续分支。 */
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  sConfigOC.OCMode = TIM_OCMODE_PWM1; /* 输出比较模式；PWM1 按比较值决定有效电平时长；本行设置为 TIM_OCMODE_PWM1。 */
  sConfigOC.Pulse = 0; /* 初始 PWM 比较值，0 表示初始化阶段不输出有效脉冲；本行设置为 0。 */
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH; /* PWM 主输出的有效电平极性；本行设置为 TIM_OCPOLARITY_HIGH。 */
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH; /* PWM 互补输出的有效电平极性；本行设置为 TIM_OCNPOLARITY_HIGH。 */
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE; /* 是否使用输出比较快速响应模式；本行设置为 TIM_OCFAST_DISABLE。 */
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET; /* 定时器主输出停止时的空闲电平；本行设置为 TIM_OCIDLESTATE_RESET。 */
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET; /* 定时器互补输出停止时的空闲电平；本行设置为 TIM_OCNIDLESTATE_RESET。 */
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) /* 把输出比较参数写入指定 PWM 通道；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) /* 把输出比较参数写入指定 PWM 通道；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE; /* 高级定时器运行状态下关闭输出的处理方式；本行设置为 TIM_OSSR_DISABLE。 */
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE; /* 高级定时器空闲状态下关闭输出的处理方式；本行设置为 TIM_OSSI_DISABLE。 */
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF; /* 配置寄存器锁定等级；本行设置为 TIM_LOCKLEVEL_OFF。 */
  sBreakDeadTimeConfig.DeadTime = 0; /* 互补输出切换的死区时间配置；本行设置为 0。 */
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE; /* 是否启用外部刹车输入功能；本行设置为 TIM_BREAK_DISABLE。 */
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH; /* 刹车输入有效电平；本行设置为 TIM_BREAKPOLARITY_HIGH。 */
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE; /* 刹车恢复后的主输出自动使能策略；本行设置为 TIM_AUTOMATICOUTPUT_DISABLE。 */
  /* 配置高级定时器的刹车、死区和输出使能策略；根据 HAL 返回值判断是否成功并决定后续分支。 */
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1); /* 配置 TIM1 电机与 TIM2 舵机的 PWM 输出复用引脚。 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
/* TIM2 init function */
void MX_TIM2_Init(void) /* 配置舵机 PWM：84 MHz/84=1 MHz 计数，20000 计数为 20 ms；下面是函数实现。 */
{ /* 开始配置舵机 PWM：84 MHz/84=1 MHz 计数，20000 计数为 20 ms的函数体。 */

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0}; /* 保存/定义定时器主模式与触发输出配置；初值来自 {0}。 */
  TIM_OC_InitTypeDef sConfigOC = {0}; /* 保存/定义PWM 输出比较通道配置；初值来自 {0}。 */

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2; /* 选择实际操作的硬件外设实例；本行设置为 TIM2。 */
  htim2.Init.Prescaler = 84-1; /* 预分频寄存器 PSC，实际分频系数为该值加 1；本行设置为 84-1。 */
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP; /* 计数方向；向上计数时从 0 数到 ARR；本行设置为 TIM_COUNTERMODE_UP。 */
  htim2.Init.Period = 20000-1; /* 自动重装载 ARR，实际周期含 ARR+1 个计数；本行设置为 20000-1。 */
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1; /* 定时器内部采样/死区时钟分频配置，不等同于 PSC；本行设置为 TIM_CLOCKDIVISION_DIV1。 */
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE; /* 是否缓存 ARR 并在更新事件时统一生效；本行设置为 TIM_AUTORELOAD_PRELOAD_ENABLE。 */
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) /* 初始化定时器的 PWM 功能；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET; /* 选择定时器输出给其他外设的触发信号；本行设置为 TIM_TRGO_RESET。 */
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE; /* 配置定时器主从同步功能；本行设置为 TIM_MASTERSLAVEMODE_DISABLE。 */
  /* 设置定时器触发输出及主从同步关系；根据 HAL 返回值判断是否成功并决定后续分支。 */
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  sConfigOC.OCMode = TIM_OCMODE_PWM1; /* 输出比较模式；PWM1 按比较值决定有效电平时长；本行设置为 TIM_OCMODE_PWM1。 */
  sConfigOC.Pulse = 0; /* 初始 PWM 比较值，0 表示初始化阶段不输出有效脉冲；本行设置为 0。 */
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH; /* PWM 主输出的有效电平极性；本行设置为 TIM_OCPOLARITY_HIGH。 */
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE; /* 是否使用输出比较快速响应模式；本行设置为 TIM_OCFAST_DISABLE。 */
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) /* 把输出比较参数写入指定 PWM 通道；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) /* 把输出比较参数写入指定 PWM 通道；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) /* 把输出比较参数写入指定 PWM 通道；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) /* 把输出比较参数写入指定 PWM 通道；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2); /* 配置 TIM1 电机与 TIM2 舵机的 PWM 输出复用引脚。 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
/* TIM3 init function */
void MX_TIM3_Init(void) /* 配置左轮编码器：PC6/PC7 输入，16 位计数器；下面是函数实现。 */
{ /* 开始配置左轮编码器：PC6/PC7 输入，16 位计数器的函数体。 */

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0}; /* 保存/定义编码器输入通道配置；初值来自 {0}。 */
  TIM_MasterConfigTypeDef sMasterConfig = {0}; /* 保存/定义定时器主模式与触发输出配置；初值来自 {0}。 */

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3; /* 选择实际操作的硬件外设实例；本行设置为 TIM3。 */
  htim3.Init.Prescaler = 0; /* 预分频寄存器 PSC，实际分频系数为该值加 1；本行设置为 0。 */
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP; /* 计数方向；向上计数时从 0 数到 ARR；本行设置为 TIM_COUNTERMODE_UP。 */
  htim3.Init.Period = 65535; /* 自动重装载 ARR，实际周期含 ARR+1 个计数；本行设置为 65535。 */
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1; /* 定时器内部采样/死区时钟分频配置，不等同于 PSC；本行设置为 TIM_CLOCKDIVISION_DIV1。 */
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE; /* 是否缓存 ARR 并在更新事件时统一生效；本行设置为 TIM_AUTORELOAD_PRELOAD_ENABLE。 */
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12; /* 编码器计数模式，TI12 使用两路相位信息；本行设置为 TIM_ENCODERMODE_TI12。 */
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING; /* 编码器输入通道 1 的边沿/极性配置；本行设置为 TIM_ICPOLARITY_RISING。 */
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI; /* 输入通道 1 信号来源；本行设置为 TIM_ICSELECTION_DIRECTTI。 */
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1; /* 输入通道 1 捕获预分频；本行设置为 TIM_ICPSC_DIV1。 */
  sConfig.IC1Filter = 5; /* 输入通道 1 数字滤波强度；本行设置为 5。 */
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING; /* 编码器输入通道 2 的边沿/极性配置；本行设置为 TIM_ICPOLARITY_RISING。 */
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI; /* 输入通道 2 信号来源；本行设置为 TIM_ICSELECTION_DIRECTTI。 */
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1; /* 输入通道 2 捕获预分频；本行设置为 TIM_ICPSC_DIV1。 */
  sConfig.IC2Filter = 5; /* 输入通道 2 数字滤波强度；本行设置为 5。 */
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK) /* 初始化定时器编码器模式和两个输入通道；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET; /* 选择定时器输出给其他外设的触发信号；本行设置为 TIM_TRGO_RESET。 */
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE; /* 配置定时器主从同步功能；本行设置为 TIM_MASTERSLAVEMODE_DISABLE。 */
  /* 设置定时器触发输出及主从同步关系；根据 HAL 返回值判断是否成功并决定后续分支。 */
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
/* TIM4 init function */
void MX_TIM4_Init(void) /* 配置右轮编码器：PD12/PD13 输入，16 位计数器；下面是函数实现。 */
{ /* 开始配置右轮编码器：PD12/PD13 输入，16 位计数器的函数体。 */

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0}; /* 保存/定义编码器输入通道配置；初值来自 {0}。 */
  TIM_MasterConfigTypeDef sMasterConfig = {0}; /* 保存/定义定时器主模式与触发输出配置；初值来自 {0}。 */

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4; /* 选择实际操作的硬件外设实例；本行设置为 TIM4。 */
  htim4.Init.Prescaler = 0; /* 预分频寄存器 PSC，实际分频系数为该值加 1；本行设置为 0。 */
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP; /* 计数方向；向上计数时从 0 数到 ARR；本行设置为 TIM_COUNTERMODE_UP。 */
  htim4.Init.Period = 65535; /* 自动重装载 ARR，实际周期含 ARR+1 个计数；本行设置为 65535。 */
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1; /* 定时器内部采样/死区时钟分频配置，不等同于 PSC；本行设置为 TIM_CLOCKDIVISION_DIV1。 */
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE; /* 是否缓存 ARR 并在更新事件时统一生效；本行设置为 TIM_AUTORELOAD_PRELOAD_ENABLE。 */
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12; /* 编码器计数模式，TI12 使用两路相位信息；本行设置为 TIM_ENCODERMODE_TI12。 */
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING; /* 编码器输入通道 1 的边沿/极性配置；本行设置为 TIM_ICPOLARITY_RISING。 */
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI; /* 输入通道 1 信号来源；本行设置为 TIM_ICSELECTION_DIRECTTI。 */
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1; /* 输入通道 1 捕获预分频；本行设置为 TIM_ICPSC_DIV1。 */
  sConfig.IC1Filter = 5; /* 输入通道 1 数字滤波强度；本行设置为 5。 */
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING; /* 编码器输入通道 2 的边沿/极性配置；本行设置为 TIM_ICPOLARITY_RISING。 */
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI; /* 输入通道 2 信号来源；本行设置为 TIM_ICSELECTION_DIRECTTI。 */
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1; /* 输入通道 2 捕获预分频；本行设置为 TIM_ICPSC_DIV1。 */
  sConfig.IC2Filter = 5; /* 输入通道 2 数字滤波强度；本行设置为 5。 */
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK) /* 初始化定时器编码器模式和两个输入通道；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET; /* 选择定时器输出给其他外设的触发信号；本行设置为 TIM_TRGO_RESET。 */
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE; /* 配置定时器主从同步功能；本行设置为 TIM_MASTERSLAVEMODE_DISABLE。 */
  /* 设置定时器触发输出及主从同步关系；根据 HAL 返回值判断是否成功并决定后续分支。 */
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
/* TIM6 init function */
void MX_TIM6_Init(void) /* 配置 10 ms 控制节拍：84 MHz/8400/100=100 Hz；下面是函数实现。 */
{ /* 开始配置 10 ms 控制节拍：84 MHz/8400/100=100 Hz的函数体。 */

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0}; /* 保存/定义定时器主模式与触发输出配置；初值来自 {0}。 */

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6; /* 选择实际操作的硬件外设实例；本行设置为 TIM6。 */
  htim6.Init.Prescaler = 8399; /* 预分频寄存器 PSC，实际分频系数为该值加 1；本行设置为 8399。 */
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP; /* 计数方向；向上计数时从 0 数到 ARR；本行设置为 TIM_COUNTERMODE_UP。 */
  htim6.Init.Period = 99; /* 自动重装载 ARR，实际周期含 ARR+1 个计数；本行设置为 99。 */
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE; /* 是否缓存 ARR 并在更新事件时统一生效；本行设置为 TIM_AUTORELOAD_PRELOAD_ENABLE。 */
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK) /* 把计数方向、预分频和周期配置写入定时器；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET; /* 选择定时器输出给其他外设的触发信号；本行设置为 TIM_TRGO_RESET。 */
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE; /* 配置定时器主从同步功能；本行设置为 TIM_MASTERSLAVEMODE_DISABLE。 */
  /* 设置定时器触发输出及主从同步关系；根据 HAL 返回值判断是否成功并决定后续分支。 */
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* tim_baseHandle) /* 为基础定时器开启时钟并配置 TIM6 中断；下面是函数实现。 */
{ /* 开始为基础定时器开启时钟并配置 TIM6 中断的函数体。 */

  if(tim_baseHandle->Instance==TIM1) /* 判断：Instance 等于 TIM1；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM1_MspInit 0 */

  /* USER CODE END TIM1_MspInit 0 */
    /* TIM1 clock enable */
    __HAL_RCC_TIM1_CLK_ENABLE(); /* 开启 TIM1 的硬件时钟，允许访问该外设。 */
  /* USER CODE BEGIN TIM1_MspInit 1 */

  /* USER CODE END TIM1_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(tim_baseHandle->Instance==TIM6) /* 判断：Instance 等于 TIM6；只响应 TIM6 控制定时器，排除其他定时器回调。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM6_MspInit 0 */

  /* USER CODE END TIM6_MspInit 0 */
    /* TIM6 clock enable */
    __HAL_RCC_TIM6_CLK_ENABLE(); /* 开启 TIM6 的硬件时钟，允许访问该外设。 */

    /* TIM6 interrupt Init */
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 0, 0); /* 设置指定中断的抢占/子优先级；数值越小优先级通常越高。 */
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn); /* 在 NVIC 中允许该硬件中断进入 CPU。 */
  /* USER CODE BEGIN TIM6_MspInit 1 */

  /* USER CODE END TIM6_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef* tim_pwmHandle) /* 为 PWM 定时器开启外设时钟；下面是函数实现。 */
{ /* 开始为 PWM 定时器开启外设时钟的函数体。 */

  if(tim_pwmHandle->Instance==TIM2) /* 判断：Instance 等于 TIM2；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM2_MspInit 0 */

  /* USER CODE END TIM2_MspInit 0 */
    /* TIM2 clock enable */
    __HAL_RCC_TIM2_CLK_ENABLE(); /* 开启 TIM2 的硬件时钟，允许访问该外设。 */
  /* USER CODE BEGIN TIM2_MspInit 1 */

  /* USER CODE END TIM2_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef* tim_encoderHandle) /* 配置编码器定时器时钟及 A/B 相复用引脚；下面是函数实现。 */
{ /* 开始配置编码器定时器时钟及 A/B 相复用引脚的函数体。 */

  GPIO_InitTypeDef GPIO_InitStruct = {0}; /* 保存/定义GPIO 模式、上下拉、速度和复用设置；初值来自 {0}。 */
  if(tim_encoderHandle->Instance==TIM3) /* 判断：Instance 等于 TIM3；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM3_MspInit 0 */

  /* USER CODE END TIM3_MspInit 0 */
    /* TIM3 clock enable */
    __HAL_RCC_TIM3_CLK_ENABLE(); /* 开启 TIM3 的硬件时钟，允许访问该外设。 */

    __HAL_RCC_GPIOC_CLK_ENABLE(); /* 开启 GPIOC 的硬件时钟，允许访问该外设。 */
    /**TIM3 GPIO Configuration
    PC6     ------> TIM3_CH1
    PC7     ------> TIM3_CH2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_6|GPIO_PIN_7。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_LOW。 */
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM3; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF2_TIM3。 */
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /* USER CODE BEGIN TIM3_MspInit 1 */

  /* USER CODE END TIM3_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(tim_encoderHandle->Instance==TIM4) /* 判断：Instance 等于 TIM4；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM4_MspInit 0 */

  /* USER CODE END TIM4_MspInit 0 */
    /* TIM4 clock enable */
    __HAL_RCC_TIM4_CLK_ENABLE(); /* 开启 TIM4 的硬件时钟，允许访问该外设。 */

    __HAL_RCC_GPIOD_CLK_ENABLE(); /* 开启 GPIOD 的硬件时钟，允许访问该外设。 */
    /**TIM4 GPIO Configuration
    PD12     ------> TIM4_CH1
    PD13     ------> TIM4_CH2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_12|GPIO_PIN_13。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_LOW。 */
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM4; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF2_TIM4。 */
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /* USER CODE BEGIN TIM4_MspInit 1 */

  /* USER CODE END TIM4_MspInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
void HAL_TIM_MspPostInit(TIM_HandleTypeDef* timHandle) /* 配置 TIM1 电机与 TIM2 舵机的 PWM 输出复用引脚；下面是函数实现。 */
{ /* 开始配置 TIM1 电机与 TIM2 舵机的 PWM 输出复用引脚的函数体。 */

  GPIO_InitTypeDef GPIO_InitStruct = {0}; /* 保存/定义GPIO 模式、上下拉、速度和复用设置；初值来自 {0}。 */
  if(timHandle->Instance==TIM1) /* 判断：Instance 等于 TIM1；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM1_MspPostInit 0 */

  /* USER CODE END TIM1_MspPostInit 0 */
    __HAL_RCC_GPIOE_CLK_ENABLE(); /* 开启 GPIOE 的硬件时钟，允许访问该外设。 */
    /**TIM1 GPIO Configuration
    PE13     ------> TIM1_CH3
    PE14     ------> TIM1_CH4
    */
    GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_13|GPIO_PIN_14。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_LOW。 */
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM1; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF1_TIM1。 */
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /* USER CODE BEGIN TIM1_MspPostInit 1 */

  /* USER CODE END TIM1_MspPostInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(timHandle->Instance==TIM2) /* 判断：Instance 等于 TIM2；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM2_MspPostInit 0 */

  /* USER CODE END TIM2_MspPostInit 0 */

    __HAL_RCC_GPIOB_CLK_ENABLE(); /* 开启 GPIOB 的硬件时钟，允许访问该外设。 */
    __HAL_RCC_GPIOA_CLK_ENABLE(); /* 开启 GPIOA 的硬件时钟，允许访问该外设。 */
    /**TIM2 GPIO Configuration
    PB10     ------> TIM2_CH3
    PB11     ------> TIM2_CH4
    PA15     ------> TIM2_CH1
    PB3     ------> TIM2_CH2
    */
    /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_3。 */
    GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_LOW。 */
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF1_TIM2。 */
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

    GPIO_InitStruct.Pin = GPIO_PIN_15; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 GPIO_PIN_15。 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_AF_PP。 */
    GPIO_InitStruct.Pull = GPIO_NOPULL; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_NOPULL。 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; /* GPIO 输出边沿速度等级，不是电机行驶速度；本行设置为 GPIO_SPEED_FREQ_LOW。 */
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2; /* 把引脚连接到指定串口或定时器的复用功能；本行设置为 GPIO_AF1_TIM2。 */
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */

  /* USER CODE BEGIN TIM2_MspPostInit 1 */

  /* USER CODE END TIM2_MspPostInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* tim_baseHandle) /* 关闭基础定时器资源并撤销对应中断；下面是函数实现。 */
{ /* 开始关闭基础定时器资源并撤销对应中断的函数体。 */

  if(tim_baseHandle->Instance==TIM1) /* 判断：Instance 等于 TIM1；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM1_MspDeInit 0 */

  /* USER CODE END TIM1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM1_CLK_DISABLE(); /* 关闭 TIM1 的硬件时钟。 */
  /* USER CODE BEGIN TIM1_MspDeInit 1 */

  /* USER CODE END TIM1_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(tim_baseHandle->Instance==TIM6) /* 判断：Instance 等于 TIM6；只响应 TIM6 控制定时器，排除其他定时器回调。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM6_MspDeInit 0 */

  /* USER CODE END TIM6_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM6_CLK_DISABLE(); /* 关闭 TIM6 的硬件时钟。 */

    /* TIM6 interrupt Deinit */
    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn); /* 在 NVIC 中禁止该硬件中断进入 CPU。 */
  /* USER CODE BEGIN TIM6_MspDeInit 1 */

  /* USER CODE END TIM6_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef* tim_pwmHandle) /* 关闭 PWM 定时器的时钟资源；下面是函数实现。 */
{ /* 开始关闭 PWM 定时器的时钟资源的函数体。 */

  if(tim_pwmHandle->Instance==TIM2) /* 判断：Instance 等于 TIM2；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM2_MspDeInit 0 */

  /* USER CODE END TIM2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM2_CLK_DISABLE(); /* 关闭 TIM2 的硬件时钟。 */
  /* USER CODE BEGIN TIM2_MspDeInit 1 */

  /* USER CODE END TIM2_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void HAL_TIM_Encoder_MspDeInit(TIM_HandleTypeDef* tim_encoderHandle) /* 关闭编码器定时器并释放对应 GPIO；下面是函数实现。 */
{ /* 开始关闭编码器定时器并释放对应 GPIO的函数体。 */

  if(tim_encoderHandle->Instance==TIM3) /* 判断：Instance 等于 TIM3；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM3_MspDeInit 0 */

  /* USER CODE END TIM3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM3_CLK_DISABLE(); /* 关闭 TIM3 的硬件时钟。 */

    /**TIM3 GPIO Configuration
    PC6     ------> TIM3_CH1
    PC7     ------> TIM3_CH2
    */
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_6|GPIO_PIN_7); /* 释放指定 GPIO 的外设配置。 */

  /* USER CODE BEGIN TIM3_MspDeInit 1 */

  /* USER CODE END TIM3_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  else if(tim_encoderHandle->Instance==TIM4) /* 判断：Instance 等于 TIM4；条件成立才执行对应语句或下一代码块。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  /* USER CODE BEGIN TIM4_MspDeInit 0 */

  /* USER CODE END TIM4_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM4_CLK_DISABLE(); /* 关闭 TIM4 的硬件时钟。 */

    /**TIM4 GPIO Configuration
    PD12     ------> TIM4_CH1
    PD13     ------> TIM4_CH2
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_12|GPIO_PIN_13); /* 释放指定 GPIO 的外设配置。 */

  /* USER CODE BEGIN TIM4_MspDeInit 1 */

  /* USER CODE END TIM4_MspDeInit 1 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

