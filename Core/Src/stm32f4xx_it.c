/*
 * 模块简介：中断入口：CPU 事件分发
 * 职责：实现异常、SysTick、TIM6、UART 和 DMA 的中断入口，并调用对应 HAL 中断处理函数。
 * 输入与输出：输入为硬件事件；HAL 根据中断标志转发至 Application 中的回调和各驱动接收函数。
 * 调用时机与链路：中断发生时由向量表进入，不需要主循环手工调用；TIM6 每 10 ms 触发，SysTick 维护毫秒时基。
 * 阅读要点：此处负责入口，控制算法在应用回调及中间层；异常死循环与正常任务 ERROR 状态不是同一层级。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "stm32f4xx_it.h" /* 引入中断入口：CPU 事件分发的声明和类型；包含头文件本身不会执行函数。 */
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern TIM_HandleTypeDef htim6; /* 保存/定义TIM6 的 HAL 句柄，保存配置与运行状态。 */
extern DMA_HandleTypeDef hdma_uart4_rx; /* 保存/定义uart4_rx 数据流的 HAL DMA 句柄。 */
extern DMA_HandleTypeDef hdma_usart2_rx; /* 保存/定义usart2_rx 数据流的 HAL DMA 句柄。 */
extern DMA_HandleTypeDef hdma_usart2_tx; /* 保存/定义usart2_tx 数据流的 HAL DMA 句柄。 */
extern DMA_HandleTypeDef hdma_usart6_rx; /* 保存/定义usart6_rx 数据流的 HAL DMA 句柄。 */
extern DMA_HandleTypeDef hdma_usart6_tx; /* 保存/定义usart6_tx 数据流的 HAL DMA 句柄。 */
extern UART_HandleTypeDef huart4; /* 保存/定义串口 4 的 HAL 句柄，保存配置与运行状态。 */
extern UART_HandleTypeDef huart5; /* 保存/定义串口 5 的 HAL 句柄，保存配置与运行状态。 */
extern UART_HandleTypeDef huart1; /* 保存/定义串口 1 的 HAL 句柄，保存配置与运行状态。 */
extern UART_HandleTypeDef huart2; /* 保存/定义串口 2 的 HAL 句柄，保存配置与运行状态。 */
extern UART_HandleTypeDef huart3; /* 保存/定义串口 3 的 HAL 句柄，保存配置与运行状态。 */
extern UART_HandleTypeDef huart6; /* 保存/定义串口 6 的 HAL 句柄，保存配置与运行状态。 */
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void) /* 处理不可屏蔽异常，当前进入停留循环；下面是函数实现。 */
{ /* 开始处理不可屏蔽异常，当前进入停留循环的函数体。 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1) /* 停留在此循环，当前路径不再继续正常初始化或任务调度。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
  /* USER CODE END NonMaskableInt_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void) /* 处理硬件故障异常，当前进入停留循环；下面是函数实现。 */
{ /* 开始处理硬件故障异常，当前进入停留循环的函数体。 */
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1) /* 停留在此循环，当前路径不再继续正常初始化或任务调度。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void) /* 处理内存访问管理异常，当前进入停留循环；下面是函数实现。 */
{ /* 开始处理内存访问管理异常，当前进入停留循环的函数体。 */
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1) /* 停留在此循环，当前路径不再继续正常初始化或任务调度。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void) /* 处理总线访问异常，当前进入停留循环；下面是函数实现。 */
{ /* 开始处理总线访问异常，当前进入停留循环的函数体。 */
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1) /* 停留在此循环，当前路径不再继续正常初始化或任务调度。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void) /* 处理非法指令等用法异常，当前进入停留循环；下面是函数实现。 */
{ /* 开始处理非法指令等用法异常，当前进入停留循环的函数体。 */
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1) /* 停留在此循环，当前路径不再继续正常初始化或任务调度。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void) /* 系统服务调用异常入口，当前无额外处理；下面是函数实现。 */
{ /* 开始系统服务调用异常入口，当前无额外处理的函数体。 */
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void) /* 调试监控异常入口，当前无额外处理；下面是函数实现。 */
{ /* 开始调试监控异常入口，当前无额外处理的函数体。 */
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void) /* 可挂起系统服务异常入口，当前无额外处理；下面是函数实现。 */
{ /* 开始可挂起系统服务异常入口，当前无额外处理的函数体。 */
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void) /* 更新 HAL 的 1 ms 系统计数，供消抖和超时判断使用；下面是函数实现。 */
{ /* 开始更新 HAL 的 1 ms 系统计数，供消抖和超时判断使用的函数体。 */
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick(); /* 将 HAL 系统毫秒计数加一个时基单位。 */
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles DMA1 stream2 global interrupt.
  */
void DMA1_Stream2_IRQHandler(void) /* 处理 DMA1_Stream2 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 DMA1_Stream2 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN DMA1_Stream2_IRQn 0 */

  /* USER CODE END DMA1_Stream2_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_uart4_rx); /* 让 HAL 处理 DMA 半满、完成或错误事件并分发回调。 */
  /* USER CODE BEGIN DMA1_Stream2_IRQn 1 */

  /* USER CODE END DMA1_Stream2_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles DMA1 stream5 global interrupt.
  */
void DMA1_Stream5_IRQHandler(void) /* 处理 DMA1_Stream5 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 DMA1_Stream5 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN DMA1_Stream5_IRQn 0 */

  /* USER CODE END DMA1_Stream5_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart2_rx); /* 让 HAL 处理 DMA 半满、完成或错误事件并分发回调。 */
  /* USER CODE BEGIN DMA1_Stream5_IRQn 1 */

  /* USER CODE END DMA1_Stream5_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles DMA1 stream6 global interrupt.
  */
void DMA1_Stream6_IRQHandler(void) /* 处理 DMA1_Stream6 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 DMA1_Stream6 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN DMA1_Stream6_IRQn 0 */

  /* USER CODE END DMA1_Stream6_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart2_tx); /* 让 HAL 处理 DMA 半满、完成或错误事件并分发回调。 */
  /* USER CODE BEGIN DMA1_Stream6_IRQn 1 */

  /* USER CODE END DMA1_Stream6_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles USART1 global interrupt.
  */
void USART1_IRQHandler(void) /* 处理 USART1 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 USART1 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN USART1_IRQn 0 */

  /* USER CODE END USART1_IRQn 0 */
  HAL_UART_IRQHandler(&huart1); /* 让 HAL 处理串口硬件标志并分发接收/错误回调。 */
  /* USER CODE BEGIN USART1_IRQn 1 */

  /* USER CODE END USART1_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles USART2 global interrupt.
  */
void USART2_IRQHandler(void) /* 处理 USART2 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 USART2 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN USART2_IRQn 0 */

  /* USER CODE END USART2_IRQn 0 */
  HAL_UART_IRQHandler(&huart2); /* 让 HAL 处理串口硬件标志并分发接收/错误回调。 */
  /* USER CODE BEGIN USART2_IRQn 1 */

  /* USER CODE END USART2_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles USART3 global interrupt.
  */
void USART3_IRQHandler(void) /* 处理 USART3 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 USART3 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN USART3_IRQn 0 */

  /* USER CODE END USART3_IRQn 0 */
  HAL_UART_IRQHandler(&huart3); /* 让 HAL 处理串口硬件标志并分发接收/错误回调。 */
  /* USER CODE BEGIN USART3_IRQn 1 */

  /* USER CODE END USART3_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles UART4 global interrupt.
  */
void UART4_IRQHandler(void) /* 处理 UART4 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 UART4 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN UART4_IRQn 0 */

  /* USER CODE END UART4_IRQn 0 */
  HAL_UART_IRQHandler(&huart4); /* 让 HAL 处理串口硬件标志并分发接收/错误回调。 */
  /* USER CODE BEGIN UART4_IRQn 1 */

  /* USER CODE END UART4_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles UART5 global interrupt.
  */
void UART5_IRQHandler(void) /* 处理 UART5 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 UART5 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN UART5_IRQn 0 */

  /* USER CODE END UART5_IRQn 0 */
  HAL_UART_IRQHandler(&huart5); /* 让 HAL 处理串口硬件标志并分发接收/错误回调。 */
  /* USER CODE BEGIN UART5_IRQn 1 */

  /* USER CODE END UART5_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles TIM6 global interrupt, DAC1 and DAC2 underrun error interrupts.
  */
void TIM6_DAC_IRQHandler(void) /* 将 TIM6 到期中断交给 HAL，随后回调采样编码器并更新轮速；下面是函数实现。 */
{ /* 开始将 TIM6 到期中断交给 HAL，随后回调采样编码器并更新轮速的函数体。 */
  /* USER CODE BEGIN TIM6_DAC_IRQn 0 */

  /* USER CODE END TIM6_DAC_IRQn 0 */
  HAL_TIM_IRQHandler(&htim6); /* 让 HAL 处理定时器事件并调用周期到期回调。 */
  /* USER CODE BEGIN TIM6_DAC_IRQn 1 */

  /* USER CODE END TIM6_DAC_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles DMA2 stream1 global interrupt.
  */
void DMA2_Stream1_IRQHandler(void) /* 处理 DMA2_Stream1 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 DMA2_Stream1 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN DMA2_Stream1_IRQn 0 */

  /* USER CODE END DMA2_Stream1_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart6_rx); /* 让 HAL 处理 DMA 半满、完成或错误事件并分发回调。 */
  /* USER CODE BEGIN DMA2_Stream1_IRQn 1 */

  /* USER CODE END DMA2_Stream1_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles DMA2 stream6 global interrupt.
  */
void DMA2_Stream6_IRQHandler(void) /* 处理 DMA2_Stream6 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 DMA2_Stream6 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN DMA2_Stream6_IRQn 0 */

  /* USER CODE END DMA2_Stream6_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart6_tx); /* 让 HAL 处理 DMA 半满、完成或错误事件并分发回调。 */
  /* USER CODE BEGIN DMA2_Stream6_IRQn 1 */

  /* USER CODE END DMA2_Stream6_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/**
  * @brief This function handles USART6 global interrupt.
  */
void USART6_IRQHandler(void) /* 处理 USART6 硬件中断并交给对应 HAL 入口分发；下面是函数实现。 */
{ /* 开始处理 USART6 硬件中断并交给对应 HAL 入口分发的函数体。 */
  /* USER CODE BEGIN USART6_IRQn 0 */

  /* USER CODE END USART6_IRQn 0 */
  HAL_UART_IRQHandler(&huart6); /* 让 HAL 处理串口硬件标志并分发接收/错误回调。 */
  /* USER CODE BEGIN USART6_IRQn 1 */

  /* USER CODE END USART6_IRQn 1 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
