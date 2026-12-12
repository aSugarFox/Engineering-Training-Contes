/*
 * 模块简介：应用层：调试命令与运行日志
 * 职责：通过 USART2 接收完整任务的启动、停止、状态与 PID 命令，并排队发送任务日志和视觉转发。
 * 输入与输出：接收使用逐字节中断；普通日志发送使用 DMA；PID 串口修改只存在 RAM，不自动保存到 Flash。
 * 调用时机与链路：接收回调把字节放入环形队列，主循环 Debug_Process 解析，各发送函数分别输出一类数据。
 * 阅读要点：保留 @START、@STOP、@ARM、@STATUS、PID、MON 和 PLOT；MON 开启会抑制视觉转发，但不停止视觉接收。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

#ifndef __DEBUG_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __DEBUG_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */

void Debug_Init(void); /* 清空调试缓存并启动 USART2 单字节中断接收；这里只声明接口，调用时才执行。 */
void Debug_Process(void); /* 主循环取命令字节、处理行结束/空闲、恢复接收并更新监视输出；这里只声明接口，调用时才执行。 */
void Debug_Report_Event(const char *event); /* 将简短事件文本放入待回复缓冲区；这里只声明接口，调用时才执行。 */
void Debug_Queue_Mission_State(uint8_t previous_state, uint8_t next_state, /* 排队记录状态切换、地图位姿、目标和舵机指令；下面是函数实现。 */
                               float x_mm, float y_mm, float yaw_deg, /* 声明/传入地图横坐标，单位毫米；地图纵坐标，单位毫米；地图航向，单位度。 */
                               /*
                                * 声明/传入日志中的导航目标横坐标，毫米；日志中的导航目标纵坐标，毫米；
                                * 日志中的导航目标航向，度。
                                */
                               float goal_x_mm, float goal_y_mm, float goal_yaw_deg,
                               int32_t target_x, int32_t target_y, /* 声明/传入期望或观测的图像横坐标，像素；日志中的目标图像纵坐标，像素。 */
                               float pitch_delta_deg, const char *reason); /* 声明/传入相对启动基准的俯仰变化，度；状态切换或故障原因文字，可为 NULL。 */
void Debug_Queue_Mission_Run(uint8_t state, float x_mm, float y_mm, float yaw_deg, /* 排队记录任务运行中的地图位姿和反馈；下面是函数实现。 */
                             /*
                              * 声明/传入日志中的导航目标横坐标，毫米；日志中的导航目标纵坐标，毫米；
                              * 日志中的导航目标航向，度。
                              */
                             float goal_x_mm, float goal_y_mm, float goal_yaw_deg,
                             float pitch_delta_deg,
                             float control_yaw_deg,
                             int32_t vision_x, int32_t vision_y,
                             uint32_t vision_age_ms, uint8_t vision_valid,
                             uint8_t vision_jump); /* 主控采用的视觉坐标、年龄、有效标记和跳变标记。 */
void Debug_Queue_Mission_Grab(uint8_t attempt, const char *result, /* 排队记录抓取检查次数、结果、数量和后续动作；下面是函数实现。 */
                              int32_t count, const char *action); /* 声明/传入数量或计数值，具体单位由本函数用途决定；抓取检查之后计划执行的动作名称。 */
/* 探查、换目标和恢复日志，随 Debug_Send_Mission_Log 发送。 */
void Debug_Queue_Mission_Target(const char *event, uint8_t from_type, uint8_t to_type);
/* 安全区对准成功或触及限角时记录一次：像素X、航向、修正角和处理动作。 */
void Debug_Queue_Mission_Zone(int32_t x_px, float yaw_deg,
                              float correction_deg, const char *action);
void Debug_Queue_Mission_Ramp(float pitch_deg, float baseline_deg, /* 排队记录坡面姿态变化及对应行程；下面是函数实现。 */
                              float delta_deg, float distance_mm); /* 声明/传入相对基准的角度变化；本次或目标行程，单位毫米。 */
/* 以下发送函数彼此独立；在 Application_Update 中注释对应调用即可关闭该类输出。 */
void Debug_Queue_Mission_Stop(void); /* 排队记录停车后的左右目标速度和 PWM。 */
void Debug_Send_Command_Reply(void); /* 发送 @START、@STATUS 等命令的回复。 */
void Debug_Send_Encoder_Count(void); /* @MON,1 后周期发送左右轮累计编码器值。 */
void Debug_Send_Encoder_Speed(void); /* @MON,1 后周期发送左右轮最近 10 ms 编码器增量。 */
void Debug_Send_Motor_State(void); /* @MON,1 后发送速度目标、实测速率、PWM和启动助力状态。 */
void Debug_Send_Position(void); /* 每 200 ms 发送当前地图 X、Y 坐标，单位毫米。 */
void Debug_Send_Mission_Log(void); /* 发送状态切换、运行、抓取和坡道等任务日志。 */
void Debug_Send_Vision_Command(void); /* 转发主控发往视觉的命令，格式 V_TX,FIND_BLOCK。 */
void Debug_Send_Vision_Log(void); /* 转发视觉板原始消息；只影响调试显示。 */
void Debug_Queue_Vision_Line(const char *line); /* 将一条视觉原文排入调试转发队列并记录最后一条；这里只声明接口，调用时才执行。 */
void Debug_RxCpltCallback(UART_HandleTypeDef *huart); /* USART2 单字节收完后入队，并重新挂接下一字节接收；这里只声明接口，调用时才执行。 */
void Debug_ErrorCallback(UART_HandleTypeDef *huart); /* 记录 USART2 接收需要恢复的标志；这里只声明接口，调用时才执行。 */

#endif /* 结束这一组条件编译或头文件重复包含保护。 */
