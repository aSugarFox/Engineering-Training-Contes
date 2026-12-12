/*
 * 模块简介：驱动层：视觉串口协议
 * 职责：通过 USART6 循环 DMA 收集字节，以换行分帧并排队；主循环把文本转换为 vision_message_t。
 * 输入与输出：接收 READY、TARGET、NO_TARGET、GRAB_RESULT、ERROR；TARGET 的 x/y 是图像像素，不是地图毫米。
 * 调用时机与链路：中断回调只收集文本；状态机调用 Poll 取消息，并通过 Send 系列接口向视觉板发送命令。
 * 阅读要点：本模块不执行图像识别或选择物块；调试日志的 V, 前缀由 Debug 添加，
 * 接收协议本身从 TARGET 等字段开始。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

#ifndef __VISION_RECEIVER_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __VISION_RECEIVER_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */

#define VISION_LINE_SIZE 96U /* 一条视觉消息的最大存储字节数，包含字符串结束符；编译时常量，不会在运行时自动变化。 */

typedef enum /* 定义枚举类型，用有意义的名字表示模式/状态，避免直接使用裸数字。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    VISION_MSG_UNKNOWN = 0, /* 未识别或无效的视觉消息类型；枚举名称代表一个离散状态/编号。 */
    VISION_MSG_READY, /* 视觉队伍设置已确认；枚举名称代表一个离散状态/编号。 */
    VISION_MSG_TARGET, /* 视觉检测到目标；枚举名称代表一个离散状态/编号。 */
    VISION_MSG_NO_TARGET, /* 视觉本次未检测到目标；枚举名称代表一个离散状态/编号。 */
    VISION_MSG_GRAB_RESULT, /* 视觉抓取检查结果；枚举名称代表一个离散状态/编号。 */
    VISION_MSG_ERROR /* 视觉端报告的错误；枚举名称代表一个离散状态/编号。 */
} vision_message_type_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

typedef enum /* 定义枚举类型，用有意义的名字表示模式/状态，避免直接使用裸数字。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    VISION_KIND_NONE = 0, /* 未指定有效目标种类；枚举名称代表一个离散状态/编号。 */
    VISION_KIND_BLOCK, /* 物块目标；枚举名称代表一个离散状态/编号。 */
    VISION_KIND_ZONE /* 安全区目标；枚举名称代表一个离散状态/编号。 */
} vision_target_kind_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

typedef enum /* 定义枚举类型，用有意义的名字表示模式/状态，避免直接使用裸数字。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    VISION_GRAB_NONE = 0, /* 未收到有效抓取结果；枚举名称代表一个离散状态/编号。 */
    VISION_GRAB_TRUE, /* 视觉报告抓取合规；枚举名称代表一个离散状态/编号。 */
    VISION_GRAB_FAIL, /* 视觉报告抓取失败；枚举名称代表一个离散状态/编号。 */
    VISION_GRAB_OVER /* 视觉报告抓取超量或不合规；枚举名称代表一个离散状态/编号。 */
} vision_grab_result_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

typedef struct /* 定义结构体类型，把相关状态字段组织在一起供模块传递和保存。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    vision_message_type_t type; /* 保存/定义物块类别或消息类型。 */
    vision_target_kind_t kind; /* 保存/定义视觉目标是物块还是安全区。 */
    vision_grab_result_t grab_result; /* 保存/定义最新视觉抓取结果枚举。 */
    int32_t x; /* 保存/定义目标图像横坐标，单位像素。 */
    int32_t y; /* 保存/定义目标图像纵坐标，单位像素。 */
    int32_t count; /* -1 if the camera omits this field. */ /* 保存/定义数量或计数值，具体单位由本函数用途决定。 */
    int32_t normal_count; /* 夹爪内普通物资数量；旧协议没有时为 -1。 */
    int32_t core_count; /* 夹爪内核心物资数量；旧协议没有时为 -1。 */
    int32_t injured_count; /* 夹爪内伤员数量；旧协议没有时为 -1。 */
    int32_t danger_count; /* 夹爪内危险目标数量；旧协议没有时为 -1。 */
    char text[24]; /* 保存/定义用于匹配或转换的字符串。 */
    char raw[VISION_LINE_SIZE]; /* 保存/定义保留的视觉原始文本，便于调试转发。 */
} vision_message_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

void Vision_Receiver_Init(void); /* 启动 USART6 循环 DMA 接收视觉字节；这里只声明接口，调用时才执行。 */
/* 按 DMA 实际写位置取出新字节，避免重复处理事件位置；这里只声明接口，调用时才执行。 */
void Vision_Receiver_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);
void Vision_Receiver_ErrorCallback(UART_HandleTypeDef *huart); /* 丢弃当前不完整视觉行，等待后续换行重新同步；这里只声明接口，调用时才执行。 */
uint8_t Vision_Receiver_Poll(vision_message_t *message); /* 从视觉队列取出并解析一条消息；有消息返回 1；这里只声明接口，调用时才执行。 */

uint8_t Vision_Receiver_Poll_Tx(char *line, uint16_t size); /* 取出已启动发送的命令副本，供调试转发。 */

HAL_StatusTypeDef Vision_Receiver_Send_Team(uint8_t red); /* 向视觉板发送红队或蓝队设置；这里只声明接口，调用时才执行。 */
HAL_StatusTypeDef Vision_Receiver_Send_Find_Block(void); /* 请求视觉板进入物块识别/搜索输出；这里只声明接口，调用时才执行。 */
HAL_StatusTypeDef Vision_Receiver_Send_Check_Grab(void); /* 请求视觉板检查夹爪内物块及数量；这里只声明接口，调用时才执行。 */
HAL_StatusTypeDef Vision_Receiver_Send_Find_Zone(void); /* 请求寻找安全区；当前正常运送状态链没有调用此接口；这里只声明接口，调用时才执行。 */
HAL_StatusTypeDef Vision_Receiver_Send_Place_Ok(void); /* 通知视觉板本次运送已被任务逻辑判定完成；这里只声明接口，调用时才执行。 */
HAL_StatusTypeDef Vision_Receiver_Send_Stop(void); /* 请求视觉板停止当前工作流程；这里只声明接口，调用时才执行。 */
HAL_StatusTypeDef Vision_Receiver_Send_Reset(void); /* 请求视觉板重置协议状态，随后重新设置队伍；这里只声明接口，调用时才执行。 */
HAL_StatusTypeDef Vision_Receiver_Send_Raw(const char *line); /* 视觉测试时原样发送一行文本，并自动补换行。 */

#endif /* 结束这一组条件编译或头文件重复包含保护。 */
