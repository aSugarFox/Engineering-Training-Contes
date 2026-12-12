/*
 * 模块简介：程序入口：连接应用层
 * 职责：完成 HAL 基础初始化和 168 MHz 系统时钟配置，然后启动应用并不断调用应用更新。
 * 输入与输出：main 不直接实现抓取和导航；这些动作由 Application 与各功能模块承担。
 * 调用时机与链路：复位启动代码调用 SystemInit 和 C 运行库后进入 main；while(1) 没有固定 10 ms 周期。
 * 阅读要点：TIM6 在后台周期触发编码器/轮速控制；UART/DMA 中断接收数据。
 * Error_Handler 是初始化失败后的停留点。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 程序入口，只负责启动应用层
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */
/* USER CODE BEGIN Includes */
#include "Application.h" /* 引入应用层：初始化与运行调度的声明和类型；包含头文件本身不会执行函数。 */
/* USER CODE END Includes */

void SystemClock_Config(void); /* 用 HSI 和 PLL 配置 168 MHz 主频及 APB 总线分频；这里只声明接口，调用时才执行。 */

int main(void) /* 初始化 HAL、系统时钟和应用，然后无限循环调用应用更新；下面是函数实现。 */
{ /* 开始初始化 HAL、系统时钟和应用，然后无限循环调用应用更新的函数体。 */
  /* 初始化HAL、Flash接口和1 ms系统时基。 */
  HAL_Init(); /* 初始化 HAL、Flash 接口和 1 ms SysTick 时基；这是后续毫秒超时判断的基础。 */

  /* 配置168 MHz系统时钟。 */
  SystemClock_Config(); /* 把 CPU 主频配置为 168 MHz，并建立定时器所依赖的总线时钟。 */

  /* 应用层内部依次初始化板级驱动、中间层和任务状态机。 */
  Application_Init(); /* 依次初始化板级外设、驱动、中间层、任务状态机，最后启动 TIM6 控制中断。 */

  while (1) /* 主循环无限重复；不是每 10 ms 一轮，TIM6 控制中断有自己独立的固定周期。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    /* 所有任务均为非阻塞更新，每次循环只执行一步。 */
    Application_Update(); /* 更新传感器、任务和串口；硬件中断可打断本函数，处理后再从被打断处继续。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void SystemClock_Config(void) /* 用 HSI 和 PLL 配置 168 MHz 主频及 APB 总线分频；下面是函数实现。 */
{ /* 开始用 HSI 和 PLL 配置 168 MHz 主频及 APB 总线分频的函数体。 */
  RCC_OscInitTypeDef RCC_OscInitStruct = {0}; /* 保存/定义振荡器与 PLL 初始化配置；初值来自 {0}。 */
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0}; /* 保存/定义系统、AHB、APB 时钟树配置；初值来自 {0}。 */

  __HAL_RCC_PWR_CLK_ENABLE(); /* 开启 PWR 的硬件时钟，允许访问该外设。 */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1); /* 选择电源电压调节档位，支持目标系统时钟。 */

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI; /* 选择需要配置的振荡器种类；本行设置为 RCC_OSCILLATORTYPE_HSI。 */
  RCC_OscInitStruct.HSIState = RCC_HSI_ON; /* 内部高速 RC 振荡器开关；本行设置为 RCC_HSI_ON。 */
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT; /* 内部 RC 时钟的校准值；本行设置为 RCC_HSICALIBRATION_DEFAULT。 */
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON; /* PLL 倍频器开关；本行设置为 RCC_PLL_ON。 */
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI; /* PLL 输入时钟来源，此工程使用 HSI；本行设置为 RCC_PLLSOURCE_HSI。 */
  RCC_OscInitStruct.PLL.PLLM = 8; /* PLL 输入预分频，输入频率先除以 M；本行设置为 8。 */
  RCC_OscInitStruct.PLL.PLLN = 168; /* PLL VCO 倍频系数；本行设置为 168。 */
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2; /* PLL 主系统时钟输出分频；本行设置为 RCC_PLLP_DIV2。 */
  RCC_OscInitStruct.PLL.PLLQ = 4; /* PLL 辅助输出分频；本行设置为 4。 */
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) /* 应用振荡器与 PLL 参数，并检查时钟是否就绪；根据 HAL 返回值判断是否成功并决定后续分支。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | /* 更新ClockType；右侧计算为 RCC_CLOCKTYPE_HCLK 按位或 RCC_CLOCKTYPE_SYSCLK |。 */
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2; /* 把 APB1 和 APB2 也加入本次时钟树配置，按位或用于组合待配置的时钟分支。 */
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; /* 主系统时钟来源，PLLCLK 表示使用 PLL 输出；本行设置为 RCC_SYSCLKSOURCE_PLLCLK。 */
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1; /* AHB 总线相对系统时钟的分频；本行设置为 RCC_SYSCLK_DIV1。 */
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4; /* 低速 APB1 总线分频；非 1 分频时其定时器时钟通常为总线时钟两倍；本行设置为 RCC_HCLK_DIV4。 */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2; /* 高速 APB2 总线分频；非 1 分频时其定时器时钟通常为总线时钟两倍；本行设置为 RCC_HCLK_DIV2。 */

  /* 应用总线分频和系统时钟来源，同时配置 Flash 等待周期；根据 HAL 返回值判断是否成功并决定后续分支。 */
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  { /* 开始此分支/循环/数据定义的代码块。 */
    Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Error_Handler(void) /* 初始化失败时停在错误处理循环；不会自行恢复任务；下面是函数实现。 */
{ /* 开始初始化失败时停在错误处理循环；不会自行恢复任务的函数体。 */
  __disable_irq(); /* 关闭可屏蔽中断，随后进入错误死循环；此路径没有恢复中断。 */
  while (1) /* 初始化失败后停留在这里；上面已关闭中断，不会继续应用更新或 TIM6 控制。 */
  { /* 开始此分支/循环/数据定义的代码块。 */
  } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

#ifdef USE_FULL_ASSERT /* 条件编译：只有该功能宏已定义才保留下面的代码。 */
void assert_failed(uint8_t *file, uint32_t line) /* 断言失败回调，当前只接收文件名与行号参数；下面是函数实现。 */
{ /* 开始断言失败回调，当前只接收文件名与行号参数的函数体。 */
  (void)file; /* 此编译分支暂不使用 file，显式丢弃以避免未使用参数警告。 */
  (void)line; /* 此编译分支暂不使用 line，显式丢弃以避免未使用参数警告。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */
