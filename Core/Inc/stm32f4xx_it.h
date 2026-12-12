/*
 * 模块简介：中断入口：CPU 事件分发
 * 职责：实现异常、SysTick、TIM6、UART 和 DMA 的中断入口，并调用对应 HAL 中断处理函数。
 * 输入与输出：输入为硬件事件；HAL 根据中断标志转发至 Application 中的回调和各驱动接收函数。
 * 调用时机与链路：中断发生时由向量表进入，不需要主循环手工调用；TIM6 每 10 ms 触发，SysTick 维护毫秒时基。
 * 阅读要点：此处负责入口，控制算法在应用回调及中间层；异常死循环与正常任务 ERROR 状态不是同一层级。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.h
  * @brief   This file contains the headers of the interrupt handlers.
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
#ifndef __STM32F4xx_IT_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __STM32F4xx_IT_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
extern "C" { /* C++ 编译时让下面的函数保持 C 语言链接名称。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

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
void NMI_Handler(void); /* 处理不可屏蔽异常，当前进入停留循环；这里只声明接口，调用时才执行。 */
void HardFault_Handler(void); /* 处理硬件故障异常，当前进入停留循环；这里只声明接口，调用时才执行。 */
void MemManage_Handler(void); /* 处理内存访问管理异常，当前进入停留循环；这里只声明接口，调用时才执行。 */
void BusFault_Handler(void); /* 处理总线访问异常，当前进入停留循环；这里只声明接口，调用时才执行。 */
void UsageFault_Handler(void); /* 处理非法指令等用法异常，当前进入停留循环；这里只声明接口，调用时才执行。 */
void SVC_Handler(void); /* 系统服务调用异常入口，当前无额外处理；这里只声明接口，调用时才执行。 */
void DebugMon_Handler(void); /* 调试监控异常入口，当前无额外处理；这里只声明接口，调用时才执行。 */
void PendSV_Handler(void); /* 可挂起系统服务异常入口，当前无额外处理；这里只声明接口，调用时才执行。 */
void SysTick_Handler(void); /* 更新 HAL 的 1 ms 系统计数，供消抖和超时判断使用；这里只声明接口，调用时才执行。 */
void DMA1_Stream2_IRQHandler(void); /* 处理 DMA1_Stream2 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
void DMA1_Stream5_IRQHandler(void); /* 处理 DMA1_Stream5 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
void DMA1_Stream6_IRQHandler(void); /* 处理 DMA1_Stream6 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
void USART1_IRQHandler(void); /* 处理 USART1 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
void USART2_IRQHandler(void); /* 处理 USART2 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
void USART3_IRQHandler(void); /* 处理 USART3 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
void UART4_IRQHandler(void); /* 处理 UART4 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
void UART5_IRQHandler(void); /* 处理 UART5 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
void TIM6_DAC_IRQHandler(void); /* 将 TIM6 到期中断交给 HAL，随后回调采样编码器并更新轮速；这里只声明接口，调用时才执行。 */
void DMA2_Stream1_IRQHandler(void); /* 处理 DMA2_Stream1 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
void DMA2_Stream6_IRQHandler(void); /* 处理 DMA2_Stream6 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
void USART6_IRQHandler(void); /* 处理 USART6 硬件中断并交给对应 HAL 入口分发；这里只声明接口，调用时才执行。 */
/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

#endif /* __STM32F4xx_IT_H */ /* 结束这一组条件编译或头文件重复包含保护。 */
