/*
 * 模块简介：驱动层：陀螺仪通信
 * 职责：通过 UART4 循环 DMA 接收 0x55、0x53 开头的 11 字节角度帧，校验后保存姿态原始值。
 * 输入与输出：主循环把 int16 原始值乘 180/32768 转成 roll、pitch、yaw，单位为度；
 * online 表示最近是否收到有效帧。
 * 调用时机与链路：UART/DMA 回调保存原始整数；Gyroscope_Process 在主循环完成浮点换算、超时判断和接收恢复。
 * 阅读要点：导航使用 yaw 相对启动值的变化；原始 yaw 并不等于地图航向，也不能直接给出地图位置。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

#ifndef __GYROSCOPE_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __GYROSCOPE_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */

typedef struct /* 定义结构体类型，把相关状态字段组织在一起供模块传递和保存。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    /* 单位：度；范围 [-180, 180)。offline 时保留最后一次角度。 */
    float yaw; /* 保存/定义航向角或待转换的航向原始值，见本函数转换处。 */
    float pitch; /* 保存/定义俯仰角或待转换的俯仰原始值，见本函数转换处。 */
    float roll; /* 保存/定义横滚角或待转换的横滚原始值，见本函数转换处。 */
    uint8_t online; /* 1：最近收到有效角度帧；0：未收到或已超时。 */ /* 保存/定义传感器最近是否有有效数据。 */
} gyroscope_data_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

void Gyroscope_Init(void); /* 清空接收状态并启动 UART4 循环 DMA；这里只声明接口，调用时才执行。 */
void Gyroscope_Process(void); /* 在主循环转换姿态角、更新在线标记并恢复接收；这里只声明接口，调用时才执行。 */
void Gyroscope_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size); /* 从 UART4 DMA 缓冲区取出新字节并拼装角度帧；这里只声明接口，调用时才执行。 */
void Gyroscope_ErrorCallback(UART_HandleTypeDef *huart); /* 标记陀螺仪接收错误，交给主循环恢复；这里只声明接口，调用时才执行。 */
/* 在主循环调用 Process 后读取；不在中断内读取此结构体。 */
const gyroscope_data_t *Gyroscope_Get_Data(void); /* 取得最新姿态结构体的只读地址；这里只声明接口，调用时才执行。 */

#endif /* 结束这一组条件编译或头文件重复包含保护。 */
