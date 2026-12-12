/*
 * 模块简介：外设配置：GPIO 初始状态
 * 职责：开启 GPIO 端口时钟，设置方向输出、辅助输出和初始电平，建立上电时的引脚状态。
 * 输入与输出：输入为工程接线配置；输出是引脚模式、电阻和电平设置，不包含导航或 PID 算法。
 * 调用时机与链路：Board_Init 最先调用；随后 Other_Init 会进一步配置按键/拨码，
 * 定时器和串口 MSP 配置复用引脚。
 * 阅读要点：普通输出、输入和外设复用是不同模式；电机方向由 Motor 在运行期间更新。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.h
  * @brief   This file contains all the function prototypes for
  *          the gpio.c file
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
#ifndef __GPIO_H__ /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __GPIO_H__ /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
extern "C" { /* C++ 编译时让下面的函数保持 C 语言链接名称。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

/* Includes ------------------------------------------------------------------*/
#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_GPIO_Init(void); /* 开启 GPIO 时钟并设置普通引脚的初始电平与工作模式；这里只声明接口，调用时才执行。 */

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */
#endif /*__ GPIO_H__ */ /* 结束这一组条件编译或头文件重复包含保护。 */

