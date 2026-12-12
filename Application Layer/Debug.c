/*
 * 模块简介：应用层：调试命令与运行日志
 * 职责：通过 USART2 接收完整任务的启动、停止、状态与 PID 命令，并排队发送任务日志和视觉转发。
 * 输入与输出：接收使用逐字节中断；普通日志发送使用 DMA；PID 串口修改只存在 RAM，不自动保存到 Flash。
 * 调用时机与链路：接收回调把字节放入环形队列，主循环 Debug_Process 解析，各发送函数分别输出一类数据。
 * 阅读要点：保留 @START、@STOP、@ARM、@STATUS、PID、MON 和 PLOT；MON 开启会抑制视觉转发，但不停止视觉接收。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "Debug.h" /* 引入应用层：调试命令与运行日志的声明和类型；包含头文件本身不会执行函数。 */
#include "usart.h" /* 引入外设配置：串口与 DMA的声明和类型；包含头文件本身不会执行函数。 */
#include "tim.h" /* 引入外设配置：定时器资源的声明和类型；包含头文件本身不会执行函数。 */
#include "Encoder.h" /* 引入驱动层：编码器测量的声明和类型；包含头文件本身不会执行函数。 */
#include "Gyroscope.h" /* 引入驱动层：陀螺仪通信的声明和类型；包含头文件本身不会执行函数。 */
#include "PWM Servo.h" /* 引入驱动层：三路舵机脉宽的声明和类型；包含头文件本身不会执行函数。 */
#include "Motion Control.h" /* 引入中间层：左右轮速度控制的声明和类型；包含头文件本身不会执行函数。 */
#include "Control Configuration.h" /* 引入中间层参数：左右轮每圈计数和 RPM 换算参数。 */
#include "Task State Machine.h" /* 引入应用层：比赛任务状态机的声明和类型；包含头文件本身不会执行函数。 */
#include "Configuration Parameters.h" /* 引入应用层：旧配置兼容入口的声明和类型；包含头文件本身不会执行函数。 */
#if VISION_DEBUG_OUTPUT /* 编译时选择此模式/条件；是否保留视觉消息的调试转发功能。 */
#include "Vision Receiver.h" /* 引入驱动层：视觉串口协议的声明和类型；包含头文件本身不会执行函数。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */
#include "Navigation.h"
#include <stdio.h> /* 引入snprintf 等格式化文本接口；包含头文件本身不会执行函数。 */
#include <stdlib.h> /* 引入字符串转整数/浮点数接口；包含头文件本身不会执行函数。 */
#include <string.h> /* 引入字符串比较和内存复制/清零接口；包含头文件本身不会执行函数。 */
#include <errno.h> /* 引入数字转换错误码 errno/ERANGE；包含头文件本身不会执行函数。 */
#include <float.h> /* 引入浮点数取值范围 FLT_MAX；包含头文件本身不会执行函数。 */

#define DEBUG_TX_SIZE          384U /* 调试发送及回复缓冲区字节数；编译时常量，不会在运行时自动变化。 */
#define DEBUG_RX_QUEUE_SIZE    256U /* 调试接收字节环形队列大小；编译时常量，不会在运行时自动变化。 */
#define DEBUG_LINE_SIZE        80U /* 调试命令行缓冲区字节数；编译时常量，不会在运行时自动变化。 */
#define DEBUG_VISION_QUEUE_SIZE 8U /* 视觉调试转发队列槽位数；编译时常量，不会在运行时自动变化。 */
#define DEBUG_MISSION_QUEUE_SIZE 8U /* 任务调试日志队列槽位数；编译时常量，不会在运行时自动变化。 */
#define DEBUG_MISSION_LINE_SIZE 320U /* 单条任务调试日志缓冲区字节数；编译时常量，不会在运行时自动变化。 */
#define DEBUG_STRINGIFY(...) #__VA_ARGS__

static uint8_t rx_it_byte; /* 保存/定义USART2 单字节中断接收的暂存字节。 */
static char tx_buffer[DEBUG_TX_SIZE]; /* 保存/定义DMA 发送使用的持久缓冲区，发送完成前不能复用。 */
static char reply_buffer[DEBUG_TX_SIZE]; /* 保存/定义命令回复的格式化缓冲区。 */
static uint8_t reply_pending; /* 保存/定义是否有回复等待串口空闲发送。 */
static volatile uint8_t rx_queue[DEBUG_RX_QUEUE_SIZE]; /* 保存/定义调试串口接收字节的环形队列。 */
static volatile uint16_t rx_write, rx_read; /* 保存/定义调试接收队列下一写位置；调试接收队列下一读位置。 */
static volatile uint8_t rx_overflow; /* 保存/定义接收环形队列是否溢出。 */
static volatile uint8_t rx_restart; /* 保存/定义USART2 接收是否需要重新挂接。 */
static char command_line[DEBUG_LINE_SIZE]; /* 保存/定义正在拼装的调试命令文本。 */
/* 保存/定义当前命令/视觉行已累计的字节数；是否正在接收一条文本命令；是否需要丢弃当前超长或损坏的行直到换行。 */
static uint8_t line_length, in_line, discard_line;
static uint8_t plot_enabled; /* 保存/定义绘图模式开关变量；是否实际输出取决于打印路径。 */
static uint8_t monitor_enabled; /* 保存/定义是否输出轮子监视数据。 */
static uint8_t vision_try_mode; /* TRY 视觉直通模式：USART2 整行原样转发到 USART6。 */
static uint32_t encoder_count_tick; /* 上次发送累计编码器值的时间。 */
static uint32_t encoder_speed_tick; /* 上次发送 10 ms 编码器增量的时间。 */
static uint32_t position_tick; /* 上次发送当前地图 X、Y 坐标的时间。 */
static uint32_t command_last_byte_tick; /* 保存/定义最近收到命令字节的时间，用于空闲结束一行。 */
static uint8_t take_byte(uint8_t *value); /* 在临界区从接收环形队列取出一个字节，成功返回 1；这里只声明接口，调用时才执行。 */
static char mission_lines[DEBUG_MISSION_QUEUE_SIZE][DEBUG_MISSION_LINE_SIZE]; /* 保存/定义待发送任务日志的环形队列。 */
static uint8_t mission_read, mission_write; /* 保存/定义下一条待发送任务日志索引；下一条任务日志写入位置。 */

#if VISION_DEBUG_OUTPUT /* 编译时选择此模式/条件；是否保留视觉消息的调试转发功能。 */
static char vision_lines[DEBUG_VISION_QUEUE_SIZE][VISION_LINE_SIZE]; /* 保存/定义待转发到调试串口的视觉日志队列。 */
static char last_vision_line[VISION_LINE_SIZE]; /* 保存/定义最近一条视觉原文，供 @STATUS 查询。 */
static uint8_t vision_read, vision_write; /* 保存/定义下一条待转发视觉日志索引；下一条视觉日志写位置。 */
static char vision_command_line[VISION_LINE_SIZE]; /* 等待转发的主控视觉命令。 */
static uint8_t vision_command_pending; /* 调试串口忙或发送失败时保留本条记录。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

void Debug_Init(void) /* 清空调试缓存并启动 USART2 单字节中断接收；下面是函数实现。 */
{ /* 开始清空调试缓存并启动 USART2 单字节中断接收的函数体。 */
    rx_write = rx_read = 0; /* 更新调试接收队列下一写位置；右侧计算为 调试接收队列下一读位置 = 0。 */
    rx_overflow = rx_restart = reply_pending = 0; /* 更新接收环形队列是否溢出；右侧计算为 USART2 接收是否需要重新挂接 = 是否有回复等待串口空闲发送 = 0。 */
    /*
     * 更新当前命令/视觉行已累计的字节数；右侧计算为 是否正在接收一条文本命令 = 是否需要丢弃当前超长或损坏
     * 的行直到换行 = 0。
     */
    line_length = in_line = discard_line = 0;
    mission_read = mission_write = 0U; /* 更新下一条待发送任务日志索引；右侧计算为 下一条任务日志写入位置 = 0U。 */
    plot_enabled = 0U; /* 清零绘图模式开关变量；是否实际输出取决于打印路径，建立下一轮处理的初始状态。 */
    /* 场地模式按需用 @MON,1 开启轮子数据，避免占用无线串口。 */
    monitor_enabled = 0U; /* 清零是否输出轮子监视数据，建立下一轮处理的初始状态。 */
    vision_try_mode = 0U; /* 上电默认运行完整任务，不进入视觉直通测试。 */
    encoder_count_tick = HAL_GetTick(); /* 记录累计编码器输出的初始时间。 */
    encoder_speed_tick = HAL_GetTick(); /* 记录编码器速度输出的初始时间。 */
    position_tick = HAL_GetTick(); /* 记录地图坐标输出的初始时间。 */
    command_last_byte_tick = HAL_GetTick(); /* 更新最近收到命令字节的时间，用于空闲结束一行；数据来源：读取上电以来的毫秒计数。 */
#if VISION_DEBUG_OUTPUT /* 编译时选择此模式/条件；是否保留视觉消息的调试转发功能。 */
    vision_read = vision_write = 0U; /* 更新下一条待转发视觉日志索引；右侧计算为 下一条视觉日志写位置 = 0U。 */
    last_vision_line[0] = '\0'; /* 更新最近一条视觉原文，供 @STATUS 查询；右侧计算为 '\0'。 */
    vision_command_pending = 0U; /* 清除尚未转发的命令标记。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */
    if (HAL_UART_Receive_IT(&huart2, &rx_it_byte, 1U) != HAL_OK) /* 挂接下一字节/指定长度的串口中断接收；根据 HAL 返回值判断是否成功并决定后续分支。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void receive_byte(uint8_t value) /* 把一个无线串口字节放入接收环形队列，满时标记溢出；下面是函数实现。 */
{ /* 开始把一个无线串口字节放入接收环形队列，满时标记溢出的函数体。 */
    /*
     * 保存/定义环形队列下一个位置，等于读指针时表示无可用槽位；
     * 初值来自 ((调试接收队列下一写位置 + 1U) % 调试接收字节环形队列大小)。
     */
    uint16_t next = (uint16_t)((rx_write + 1U) % DEBUG_RX_QUEUE_SIZE);
    if (next == rx_read) /* 判断：下一槽位  等于  调试接收队列下一读位置；条件成立才执行对应语句或下一代码块。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        rx_overflow = 1; /* 将接收环形队列是否溢出设为 1，表示已成立/已准备。 */
        return; /* 结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    rx_queue[rx_write] = value; /* 更新调试串口接收字节的环形队列；右侧计算为 输入值。 */
    rx_write = next; /* 更新调试接收队列下一写位置；右侧计算为 下一槽位。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Debug_RxCpltCallback(UART_HandleTypeDef *huart) /* USART2 单字节收完后入队，并重新挂接下一字节接收；下面是函数实现。 */
{ /* 开始USART2 单字节收完后入队，并重新挂接下一字节接收的函数体。 */
    if (huart->Instance != USART2) return; /* 判断：本次回调串口  不等于  USART2；成立时：结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    receive_byte(rx_it_byte); /* 把一个无线串口字节放入接收环形队列，满时标记溢出。 */
    if (HAL_UART_Receive_IT(&huart2, &rx_it_byte, 1U) != HAL_OK) /* 挂接下一字节/指定长度的串口中断接收；根据 HAL 返回值判断是否成功并决定后续分支。 */
        rx_restart = 1U; /* 将USART2 接收是否需要重新挂接设为 1，表示已成立/已准备。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Debug_ErrorCallback(UART_HandleTypeDef *huart) /* 记录 USART2 接收需要恢复的标志；下面是函数实现。 */
{ /* 开始记录 USART2 接收需要恢复的标志的函数体。 */
    if (huart->Instance == USART2) rx_restart = 1U; /* 判断：本次回调串口  等于  USART2；成立时：将USART2 接收是否需要重新挂接设为 1，表示已成立/已准备。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t take_byte(uint8_t *value) /* 在临界区从接收环形队列取出一个字节，成功返回 1；下面是函数实现。 */
{ /* 开始在临界区从接收环形队列取出一个字节，成功返回 1的函数体。 */
    uint8_t available = 0; /* 保存/定义本次是否成功从队列取到一个字节；初值来自 0。 */
    uint32_t primask = __get_PRIMASK(); /* 保存/定义进入临界区之前的中断屏蔽状态；初值来自 __get_PRIMASK()。 */
    __disable_irq(); /* 暂时屏蔽可屏蔽中断，防止共享数据被同时修改。 */
    if (rx_read != rx_write) /* 判断：调试接收队列下一读位置  不等于  调试接收队列下一写位置；条件成立才执行对应语句或下一代码块。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        *value = rx_queue[rx_read]; /* 更新当前输入值或待处理字节；右侧计算为 调试串口接收字节的环形队列[调试接收队列下一读位置]。 */
        /*
         * 更新调试接收队列下一读位置；右侧计算为 ((调试接收队列下一读位置 + 1U) % 调试接收字节环形队列大小
         * )。
         */
        rx_read = (uint16_t)((rx_read + 1U) % DEBUG_RX_QUEUE_SIZE);
        available = 1; /* 将本次是否成功从队列取到一个字节设为 1，表示已成立/已准备。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    __set_PRIMASK(primask); /* 恢复之前保存的中断屏蔽状态。 */
    return available; /* 向调用者返回本次是否成功从队列取到一个字节。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void reply(const char *text) /* 格式化一条带换行的命令回复并标记待发送；下面是函数实现。 */
{ /* 开始格式化一条带换行的命令回复并标记待发送的函数体。 */
    snprintf(reply_buffer, sizeof(reply_buffer), "%s\r\n", text); /* 在缓冲区容量内格式化日志，返回所需字符数供后续检查是否截断。 */
    reply_pending = 1; /* 将是否有回复等待串口空闲发送设为 1，表示已成立/已准备。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void stop_mission(void) /* 停止完整比赛任务并生成停车回复；下面是函数实现。 */
{ /* 开始停止完整比赛任务并生成停车回复的函数体。 */
    Task_Stop(); /* 切换到停止状态并请求视觉停止。 */
    reply("STOPPED"); /* 格式化一条带换行的命令回复并标记待发送。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Debug_Report_Event(const char *event) /* 将简短事件文本放入待回复缓冲区；下面是函数实现。 */
{ /* 开始将简短事件文本放入待回复缓冲区的函数体。 */
    reply(event); /* 格式化一条带换行的命令回复并标记待发送。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void single_command(uint8_t value) /* 解释无需换行的单字符停车命令；下面是函数实现。 */
{ /* 开始解释无需换行的单字符停车命令的函数体。 */
    /*
     * 判断：输入值  大于或等于  'a'  并且  输入值  小于或等于  'z'；成立时：更新当前输入值或待处理字节；
     * 右侧计算为 (输入值 - 'a' + 'A')；&& 要求相关条件同时成立。
     */
    if (value >= 'a' && value <= 'z') value = (uint8_t)(value - 'a' + 'A');
    switch (value) /* 根据当前输入值或待处理字节选择一个分支执行。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        case 'S': stop_mission(); break; /* 处理本行指定的单字符指令，执行对应动作后退出 switch 分支。 */
        default: break; /* 没有匹配到前面的分支时使用默认处理。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t split_fields(char *line, char **fields, uint8_t capacity) /* 把逗号替换为字符串结束符，记录各字段起始地址；下面是函数实现。 */
{ /* 开始把逗号替换为字符串结束符，记录各字段起始地址的函数体。 */
    uint8_t count = 1; /* 保存/定义数量或计数值，具体单位由本函数用途决定；初值来自 1。 */
    fields[0] = line; /* 更新逗号分隔字段的起始地址数组；右侧计算为 正在拆分、组装或排队的一条文本。 */
    while (*line) /* 只要本行条件成立就继续循环；正在拆分、组装或排队的一条文本。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        if (*line == ',') /* 判断：*正在拆分、组装或排队的一条文本  等于  ','；条件成立才执行对应语句或下一代码块。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            /*
             * 判断：数量/计数  等于  字段/数组允许的最大容量；成立时：返回 0，
             * 表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。
             */
            if (count == capacity) return 0;
            *line = '\0'; /* 更新正在拆分、组装或排队的一条文本；右侧计算为 '\0'。 */
            fields[count++] = line + 1; /* 更新逗号分隔字段的起始地址数组；右侧计算为 正在拆分、组装或排队的一条文本 + 1。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        ++line; /* 递增正在拆分、组装或排队的一条文本，供下一次处理使用。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    return count; /* 向调用者返回数量或计数值，具体单位由本函数用途决定。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t parse_float(const char *text, float *output) /* 严格转换浮点命令参数，排除无效文本、溢出和非有限值；下面是函数实现。 */
{ /* 开始严格转换浮点命令参数，排除无效文本、溢出和非有限值的函数体。 */
    char *end; /* 保存/定义数字转换后第一个未被解析字符的地址。 */
    float value; /* 保存/定义当前输入值或待处理字节。 */
    errno = 0; /* 清零errno，建立下一轮处理的初始状态。 */
    value = strtof(text, &end); /* 更新当前输入值或待处理字节；数据来源：把文本转换为浮点数并保留停止位置。 */
    /*
     * 判断：数字转换后第一个未被解析字符的地址  等于  用于匹配或转换的字符串  或者  *数字转换后第一个未被
     * 解析字符的地址  不等于  '\0'  或者  数字转换错误码  等于  数值范围错误  或者；
     * || 表示满足其中一个条件即可。
     */
    if (end == text || *end != '\0' || errno == ERANGE ||
        /*
         * 继续组合条件：取反 (输入值  大于或等于  -最大有限浮点数  并且  输入值  小于或等于  最大有限浮点
         * 数)) return 0；与前面的条件一起决定是否进入分支。
         */
        !(value >= -FLT_MAX && value <= FLT_MAX)) return 0;
    *output = value; /* 更新算法输出值或用于写出结果的指针；右侧计算为 输入值。 */
    return 1; /* 返回 1，表示此检查成立/动作完成/已取得数据；由调用者进入对应后续流程。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void reply_gains(void) /* 读取左右轮 PID 增益并生成查询回复；下面是函数实现。 */
{ /* 开始读取左右轮 PID 增益并生成查询回复的函数体。 */
    wheel_pid_gains_t left, right; /* 保存/定义左轮的输出、计数或参数，具体单位由当前函数定义；右轮的输出、计数或参数，具体单位由当前函数定义。 */
    Motion_Control_Get_PID(WHEEL_LEFT, &left); /* 在临界区复制一侧轮速 PID 参数。 */
    Motion_Control_Get_PID(WHEEL_RIGHT, &right); /* 在临界区复制一侧轮速 PID 参数。 */
    snprintf(reply_buffer, sizeof(reply_buffer), /* 在缓冲区容量内格式化日志，返回所需字符数供后续检查是否截断。 */
             /* 日志/协议格式字符串的一部分；与相邻字符串在编译时拼接，% 占位符由后续实参填入。 */
             "PID_L=%.4f,%.4f,%.4f;PID_R=%.4f,%.4f,%.4f;PWM_LIMIT=%.1f;T=%ums\r\n",
             /*
              * 继续上一行的参数或运算：左轮的输出、计数或参数，具体单位由当前函数定义；比例增益，
              * 决定当前误差的修正力度；每次调用的积分增益，固定控制周期下使用。
              */
             (double)left.kp, (double)left.ki, (double)left.kd,
             /*
              * 继续上一行的参数或运算：右轮的输出、计数或参数，具体单位由当前函数定义；比例增益，
              * 决定当前误差的修正力度；每次调用的积分增益，固定控制周期下使用。
              */
             (double)right.kp, (double)right.ki, (double)right.kd,
             /*
              * 继续上一行的参数或运算：闭环 PWM 绝对值上限，百分比，不是目标轮速；日志/控制约定的采样周期；
              * 实际硬件周期还由 TIM6 PSC/ARR 决定。
              */
             (double)WHEEL_PID_PWM_LIMIT, (unsigned int)ROBOT_CONTROL_PERIOD_MS);
    reply_pending = 1; /* 将是否有回复等待串口空闲发送设为 1，表示已成立/已准备。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static const char *task_state_name(task_state_t state) /* 把状态枚举转换成日志中的可读英文名称；下面是函数实现。 */
{ /* 开始把状态枚举转换成日志中的可读英文名称的函数体。 */
    switch (state) /* 根据状态值或调用者提供的状态快照地址选择一个分支执行。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        case TASK_WAIT_START: return "WAIT_START"; /* 把等待启动条件和启动命令转换为对应日志字符串并立即返回。 */
        case TASK_EXIT_START: return "EXIT_START"; /* 把按初始航向离开起点转换为对应日志字符串并立即返回。 */
        case TASK_FIRST_CENTER_TURN: return "FIRST_CENTER_TURN";
        case TASK_FIRST_CENTER_DRIVE: return "FIRST_CENTER_DRIVE";
        case TASK_FIRST_SCATTER_OPEN: return "FIRST_SCATTER_OPEN";
        case TASK_FIRST_SCATTER_BACK: return "FIRST_SCATTER_BACK";
        case TASK_TURN_TO_SEARCH: return "TURN_SEARCH"; /* 把先转向下一搜索点转换为对应日志字符串并立即返回。 */
        case TASK_DRIVE_TO_SEARCH: return "DRIVE_SEARCH"; /* 把导航到下一搜索点转换为对应日志字符串并立即返回。 */
        case TASK_CAMERA_SEARCH: return "CAMERA_SEARCH"; /* 把设置搜索视角和抓取工作高度并等待舵机转换为对应日志字符串并立即返回。 */
        case TASK_SEARCH_TARGET: return "SEARCH_TARGET"; /* 把转动搜索并筛选允许抓取的候选物块转换为对应日志字符串并立即返回。 */
        case TASK_SEPARATE_BACK: return "SEPARATE_BACK";
        case TASK_SEPARATE_HIT: return "SEPARATE_HIT";
    case TASK_SEPARATE_OPEN: return "SEPARATE_OPEN";
        case TASK_SEPARATE_RETURN: return "SEPARATE_RETURN";
        case TASK_CAMERA_RETRY_LOW: return "CAMERA_RETRY_LOW";
        case TASK_COARSE_APPROACH: return "COARSE_APPROACH"; /* 把搜索视角下对准并粗接近物块转换为对应日志字符串并立即返回。 */
        case TASK_CAMERA_VERIFY: return "CAMERA_VERIFY"; /* 把下降摄像头并等待新视角稳定转换为对应日志字符串并立即返回。 */
        case TASK_FINE_APPROACH: return "FINE_APPROACH"; /* 把近看视角下接近夹爪目标像素转换为对应日志字符串并立即返回。 */



        case TASK_CLOSE_GRIPPER: return "CLOSE_GRIPPER"; /* 把闭合夹爪并等待夹持动作完成转换为对应日志字符串并立即返回。 */
        case TASK_CHECK_TARGET: return "CHECK_TARGET"; /* 把请求并检查视觉抓取结果转换为对应日志字符串并立即返回。 */
        case TASK_REJECT_TARGET: return "REJECT_TARGET"; /* 把不合规时松爪并清空货物记录转换为对应日志字符串并立即返回。 */
        case TASK_CAPTURE_BACK: return "CAPTURE_BACK";
        case TASK_TURN_TO_PUSH_POINT: return "TURN_PUSH_POINT";
        case TASK_DRIVE_TO_PUSH_POINT: return "DRIVE_PUSH_POINT";
        case TASK_ALIGN_PUSH_POINT: return "ALIGN_PUSH_POINT";
        case TASK_FIND_ZONE: return "FIND_ZONE";
        case TASK_ALIGN_ZONE: return "ALIGN_ZONE";
        case TASK_PUSH_BEFORE_RELEASE: return "PUSH_BEFORE_RELEASE";
        case TASK_RELEASE_TARGET: return "RELEASE_TARGET"; /* 把打开夹爪释放；当前推进超时/堵转也可能进入转换为对应日志字符串并立即返回。 */
        case TASK_PUSH_AFTER_RELEASE: return "PUSH_AFTER_RELEASE";
        case TASK_LIFT_FOR_ESCAPE: return "LIFT_ESCAPE"; /* 把抬起机构以便倒退出安全区转换为对应日志字符串并立即返回。 */
        case TASK_ESCAPE_SAFE_ZONE: return "ESCAPE_SAFE"; /* 把保持入口航向倒退固定距离转换为对应日志字符串并立即返回。 */
        case TASK_CYCLE_COMPLETE: return "CYCLE_COMPLETE"; /* 把恢复搜索姿态并开始下一轮转换为对应日志字符串并立即返回。 */
        case TASK_STOPPED: return "STOPPED"; /* 把停止状态，每轮继续清零运动输出转换为对应日志字符串并立即返回。 */
        case TASK_RECOVERY_BACK: return "RECOVERY_BACK";
        case TASK_RECOVERY_TURN: return "RECOVERY_TURN";
        case TASK_WAIT_SENSOR: return "WAIT_SENSOR";
        case TASK_FINE_REALIGN_BACK: return "FINE_REALIGN_BACK";
        case TASK_ERROR: return "ERROR"; /* 把故障状态，每轮继续清零运动输出转换为对应日志字符串并立即返回。 */
        default: return "UNKNOWN"; /* 没有匹配到前面的分支时使用默认处理。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void queue_mission_line(const char *line) /* 把一条完整任务日志排入环形发送队列；下面是函数实现。 */
{ /* 开始把一条完整任务日志排入环形发送队列的函数体。 */
    /*
     * 保存/定义环形队列下一个位置，等于读指针时表示无可用槽位；
     * 初值来自 ((下一条任务日志写入位置 + 1U) % 任务调试日志队列槽位数)。
     */
    uint8_t next = (uint8_t)((mission_write + 1U) % DEBUG_MISSION_QUEUE_SIZE);

    if (next == mission_read) return; /* 判断：下一槽位  等于  下一条待发送任务日志索引；成立时：结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    strncpy(mission_lines[mission_write], line, DEBUG_MISSION_LINE_SIZE - 1U); /* 在指定长度内复制文本；后续需要确保字符串结束符。 */
    /*
     * 继续上一行的参数或运算：待发送任务日志的环形队列；下一条任务日志写入位置；
     * 单条任务调试日志缓冲区字节数。
     */
    mission_lines[mission_write][DEBUG_MISSION_LINE_SIZE - 1U] = '\0';
    mission_write = next; /* 更新下一条任务日志写入位置；右侧计算为 下一槽位。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Debug_Queue_Mission_State(uint8_t previous_state, uint8_t next_state, /* 排队记录状态切换、地图位姿、目标和舵机指令；下面是函数实现。 */
                               float x_mm, float y_mm, float yaw_deg, /* 声明/传入地图横坐标，单位毫米；地图纵坐标，单位毫米；地图航向，单位度。 */
                               /*
                                * 声明/传入日志中的导航目标横坐标，毫米；日志中的导航目标纵坐标，毫米；
                                * 日志中的导航目标航向，度。
                                */
                               float goal_x_mm, float goal_y_mm, float goal_yaw_deg,
                               int32_t target_x, int32_t target_y, /* 声明/传入期望或观测的图像横坐标，像素；日志中的目标图像纵坐标，像素。 */
                               float pitch_delta_deg, const char *reason) /* 声明/传入相对启动基准的俯仰变化，度；状态切换或故障原因文字，可为 NULL。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    char line[DEBUG_MISSION_LINE_SIZE]; /* 保存/定义正在拆分、组装或排队的一条文本。 */

    snprintf(line, sizeof(line), /* 在缓冲区容量内格式化日志，返回所需字符数供后续检查是否截断。 */
             "M,STATE,%s->%s,pos=%.0f/%.0f,yaw=%.1f,goal=%.0f/%.0f/%.1f," /* 日志/协议格式字符串的一部分；与相邻字符串在编译时拼接，% 占位符由后续实参填入。 */
             "target=%ld/%ld,pitch_d=%.2f,servo=%u/%u/%u,reason=%s", /* 日志/协议格式字符串的一部分；与相邻字符串在编译时拼接，% 占位符由后续实参填入。 */
             task_state_name((task_state_t)previous_state), /* 把状态枚举转换成日志中的可读英文名称。 */
             task_state_name((task_state_t)next_state), /* 把状态枚举转换成日志中的可读英文名称。 */
             (double)x_mm, (double)y_mm, (double)yaw_deg, /* 继续上一行的参数或运算：地图横坐标，单位毫米；地图纵坐标，单位毫米；地图航向，单位度。 */
             /*
              * 继续上一行的参数或运算：日志中的导航目标横坐标，毫米；日志中的导航目标纵坐标，毫米；
              * 日志中的导航目标航向，度。
              */
             (double)goal_x_mm, (double)goal_y_mm, (double)goal_yaw_deg,
             /*
              * 继续上一行的参数或运算：期望或观测的图像横坐标，像素；日志中的目标图像纵坐标，像素；
              * 相对启动基准的俯仰变化，度。
              */
             (long)target_x, (long)target_y, (double)pitch_delta_deg,
             (unsigned int)PWM_Servo_Get_Pulse(SERVO_GRIPPER_LIFT), /* 继续传入/计算上一表达式的参数：读回软件设置的舵机脉宽；0 表示已关闭。 */
             (unsigned int)PWM_Servo_Get_Pulse(SERVO_GRIPPER_CLAW), /* 继续传入/计算上一表达式的参数：读回软件设置的舵机脉宽；0 表示已关闭。 */
             (unsigned int)PWM_Servo_Get_Pulse(SERVO_CAMERA_LIFT), /* 继续传入/计算上一表达式的参数：读回软件设置的舵机脉宽；0 表示已关闭。 */
             reason != NULL ? reason : "-"); /* 继续上一行的参数或运算：状态切换或故障原因文字，可为 NULL。 */
    queue_mission_line(line); /* 把一条完整任务日志排入环形发送队列。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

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
                             uint8_t vision_jump) /* 主控实际采用的视觉目标与有效状态。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    char line[DEBUG_MISSION_LINE_SIZE]; /* 保存/定义正在拆分、组装或排队的一条文本。 */

    snprintf(line, sizeof(line), /* 在缓冲区容量内格式化日志，返回所需字符数供后续检查是否截断。 */
             "M,RUN,state=%s,pos=%.0f/%.0f,yaw=%.1f,goal=%.0f/%.0f/%.1f," /* 日志/协议格式字符串的一部分；与相邻字符串在编译时拼接，% 占位符由后续实参填入。 */
             "enc=%ld/%ld,pitch_d=%.2f,servo=%u/%u/%u", /* 日志/协议格式字符串的一部分；与相邻字符串在编译时拼接，% 占位符由后续实参填入。 */
             task_state_name((task_state_t)state), /* 把状态枚举转换成日志中的可读英文名称。 */
             (double)x_mm, (double)y_mm, (double)yaw_deg, /* 继续上一行的参数或运算：地图横坐标，单位毫米；地图纵坐标，单位毫米；地图航向，单位度。 */
             /*
              * 继续上一行的参数或运算：日志中的导航目标横坐标，毫米；日志中的导航目标纵坐标，毫米；
              * 日志中的导航目标航向，度。
              */
             (double)goal_x_mm, (double)goal_y_mm, (double)goal_yaw_deg,
             (long)Encoder_Get_Left_Count(), (long)Encoder_Get_Right_Count(), /* 继续传入/计算上一表达式的参数：读取左轮累计有符号计数。 */
             (double)pitch_delta_deg, /* 继续上一行的参数或运算：相对启动基准的俯仰变化，度。 */
             (unsigned int)PWM_Servo_Get_Pulse(SERVO_GRIPPER_LIFT), /* 继续传入/计算上一表达式的参数：读回软件设置的舵机脉宽；0 表示已关闭。 */
             (unsigned int)PWM_Servo_Get_Pulse(SERVO_GRIPPER_CLAW), /* 继续传入/计算上一表达式的参数：读回软件设置的舵机脉宽；0 表示已关闭。 */
             (unsigned int)PWM_Servo_Get_Pulse(SERVO_CAMERA_LIFT)); /* 继续传入/计算上一表达式的参数：读回软件设置的舵机脉宽；0 表示已关闭。 */
    {
        size_t length = strlen(line);
        snprintf(line + length, sizeof(line) - length,
                 ",vision=%ld/%ld,age=%lu,valid=%u,jump=%u",
                 (long)vision_x, (long)vision_y, (unsigned long)vision_age_ms,
                 (unsigned int)vision_valid, (unsigned int)vision_jump);
    }
    /* 记录运动反馈，包含抓取后后退和前往推点。 */
    if (state == TASK_EXIT_START ||
        state == TASK_FIRST_CENTER_TURN ||
        state == TASK_FIRST_CENTER_DRIVE ||
        state == TASK_FIRST_SCATTER_BACK ||
        state == TASK_SEPARATE_BACK ||
        state == TASK_SEPARATE_HIT ||
        state == TASK_SEPARATE_RETURN ||
        state == TASK_ALIGN_ZONE ||
        state == TASK_TURN_TO_SEARCH ||
        state == TASK_TURN_TO_PUSH_POINT ||
        state == TASK_ALIGN_PUSH_POINT ||
        state == TASK_CAPTURE_BACK ||
        state == TASK_DRIVE_TO_PUSH_POINT ||
        state == TASK_DRIVE_TO_SEARCH ||
        state == TASK_COARSE_APPROACH ||
        state == TASK_FINE_APPROACH ||
        state == TASK_FINE_REALIGN_BACK ||
        state == TASK_FIND_ZONE ||
        state == TASK_PUSH_BEFORE_RELEASE ||
        state == TASK_RELEASE_TARGET ||
        state == TASK_PUSH_AFTER_RELEASE ||
        state == TASK_LIFT_FOR_ESCAPE ||
        state == TASK_ESCAPE_SAFE_ZONE ||
        state == TASK_RECOVERY_BACK ||
        state == TASK_RECOVERY_TURN)
    {
        size_t length = strlen(line);
        motion_state_t motion;

        Motion_Control_Get_State(&motion); /* 同一控制时刻的目标、实测速率与输出。 */
        snprintf(line + length, sizeof(line) - length,
                 ",set=%.1f/%.1f,spd=%d/%d,pwm=%d/%d",
                 (double)motion.left_target, (double)motion.right_target,
                 (int)motion.left_speed, (int)motion.right_speed,
                 (int)motion.left_pwm, (int)motion.right_pwm);
    }
    if (state == TASK_TURN_TO_SEARCH || state == TASK_TURN_TO_PUSH_POINT ||
        state == TASK_ALIGN_PUSH_POINT || state == TASK_CAPTURE_BACK ||
        state == TASK_DRIVE_TO_PUSH_POINT || state == TASK_ESCAPE_SAFE_ZONE ||
        state == TASK_RECOVERY_BACK || state == TASK_RECOVERY_TURN ||
        state == TASK_PUSH_BEFORE_RELEASE || state == TASK_PUSH_AFTER_RELEASE)
    {
        size_t length = strlen(line);
        snprintf(line + length, sizeof(line) - length, ",yaw_err=%.1f",
                 (double)Navigation_Angle_Error(control_yaw_deg, yaw_deg));
    }
    queue_mission_line(line); /* 把一条完整任务日志排入环形发送队列。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Debug_Queue_Mission_Grab(uint8_t attempt, const char *result, /* 排队记录抓取检查次数、结果、数量和后续动作；下面是函数实现。 */
                              int32_t count, const char *action) /* 声明/传入数量或计数值，具体单位由本函数用途决定；抓取检查之后计划执行的动作名称。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    char line[DEBUG_MISSION_LINE_SIZE]; /* 保存/定义正在拆分、组装或排队的一条文本。 */

    snprintf(line, sizeof(line), "M,GRAB,attempt=%u,result=%s,count=%ld,action=%s", /* 在缓冲区容量内格式化日志，返回所需字符数供后续检查是否截断。 */
             /*
              * 继续上一行的参数或运算：本次抓取检查发送次数；本次结果值或输出标记；数量或计数值，
              * 具体单位由本函数用途决定。
              */
             (unsigned int)attempt, result, (long)count, action);
    queue_mission_line(line); /* 把一条完整任务日志排入环形发送队列。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static const char *mission_target_name(uint8_t type)
{
    switch ((task_target_t)type)
    {
        case TASK_TARGET_NORMAL: return "normal";
        case TASK_TARGET_CORE: return "core";
        case TASK_TARGET_INJURED: return "hurt";
        default: return "none";
    }
}

void Debug_Queue_Mission_Target(const char *event, uint8_t from_type, uint8_t to_type)
{
    char line[DEBUG_MISSION_LINE_SIZE];
    snprintf(line, sizeof(line), "M,TARGET,%s,from=%s,to=%s", event,
             mission_target_name(from_type), mission_target_name(to_type));
    queue_mission_line(line);
}

/* 只记录对准成功和限角事件，沿用任务日志队列发送。 */
void Debug_Queue_Mission_Zone(int32_t x_px, float yaw_deg,
                              float correction_deg, const char *action)
{
    char line[DEBUG_MISSION_LINE_SIZE];

    snprintf(line, sizeof(line),
             "M,ZONE,x=%ld,yaw=%.1f,offset=%.1f,action=%s",
             (long)x_px, (double)yaw_deg, (double)correction_deg, action);
    queue_mission_line(line);
}

void Debug_Queue_Mission_Ramp(float pitch_deg, float baseline_deg, /* 排队记录坡面姿态变化及对应行程；下面是函数实现。 */
                              float delta_deg, float distance_mm) /* 声明/传入相对基准的角度变化；本次或目标行程，单位毫米。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    char line[DEBUG_MISSION_LINE_SIZE]; /* 保存/定义正在拆分、组装或排队的一条文本。 */

    snprintf(line, sizeof(line), /* 在缓冲区容量内格式化日志，返回所需字符数供后续检查是否截断。 */
             "M,RAMP,pitch=%.2f,base=%.2f,delta=%.2f,distance=%.0f", /* 日志/协议格式字符串的一部分；与相邻字符串在编译时拼接，% 占位符由后续实参填入。 */
             (double)pitch_deg, (double)baseline_deg, /* 继续上一行的参数或运算：当前俯仰角，度；姿态比较使用的基准角度。 */
             (double)delta_deg, (double)distance_mm); /* 继续上一行的参数或运算：相对基准的角度变化；本次或目标行程，单位毫米。 */
    queue_mission_line(line); /* 把一条完整任务日志排入环形发送队列。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Debug_Queue_Mission_Stop(void) /* 记录停车后的运动输出，便于实车确认已经停止。 */
{
    char line[DEBUG_MISSION_LINE_SIZE];
    motion_state_t motion;

    Motion_Control_Get_State(&motion);
    snprintf(line, sizeof(line),
             "M,STOP,set=%.1f/%.1f,pwm=%d/%d",
             (double)motion.left_target, (double)motion.right_target,
             (int)motion.left_pwm, (int)motion.right_pwm);
    queue_mission_line(line);
}

static void reply_status(void) /* 采集任务、轮子、姿态、舵机和 IO 快照，生成 SYS 状态回复；下面是函数实现。 */
{ /* 开始采集任务、轮子、姿态、舵机和 IO 快照，生成 SYS 状态回复的函数体。 */
    task_context_t task; /* 保存/定义任务上下文，保存状态、队伍、物块类别和载货信息。 */
    motion_state_t motion; /* 保存/定义运动状态快照/共享状态，保存模式、目标、实测速率与 PWM。 */
    const gyroscope_data_t *gyro = Gyroscope_Get_Data(); /* 保存/定义陀螺仪最新姿态结构体的只读指针；初值来自 Gyroscope_Get_Data()。 */
    uint8_t left_ab; /* 保存/定义左编码器 A/B 相当前电平组成的两位值。 */
    uint8_t right_ab; /* 保存/定义右编码器 A/B 相当前电平组成的两位值。 */
#if VISION_DEBUG_OUTPUT /* 编译时选择此模式/条件；是否保留视觉消息的调试转发功能。 */
    /*
     * 保存/定义状态回复中使用的最后视觉文本；初值来自 最近一条视觉原文[0]  不等于  '\0' ? 最近一条视觉原文
     *  : "-"；?: 根据条件在两个值中选择一个。
     */
    const char *last_vision = last_vision_line[0] != '\0' ? last_vision_line : "-";
#else /* 编译时前述条件不成立，改用下面的备用/完整模式分支。 */
    const char *last_vision = "-"; /* 保存/定义状态回复中使用的最后视觉文本；初值来自 "-"。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */

    Task_State_Machine_Get_Context(&task); /* 向调用者复制任务上下文与最近更新的位置。 */
    Motion_Control_Get_State(&motion); /* 在临界区复制一致的运动目标、实际速度和 PWM 快照。 */
    /* 更新左编码器 A/B 相当前电平组成的两位值；?: 按条件选择冒号前或后的值，真取前者、假取后者。 */
    left_ab = (uint8_t)((HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6) == GPIO_PIN_SET ? 1U : 0U) |
                        (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_SET ? 2U : 0U)); /* 继续传入/计算上一表达式的参数：读取指定 GPIO 当前电平。 */
    /* 更新右编码器 A/B 相当前电平组成的两位值；?: 按条件选择冒号前或后的值，真取前者、假取后者。 */
    right_ab = (uint8_t)((HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_12) == GPIO_PIN_SET ? 1U : 0U) |
                         (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_13) == GPIO_PIN_SET ? 2U : 0U)); /* 继续传入/计算上一表达式的参数：读取指定 GPIO 当前电平。 */
    snprintf(reply_buffer, sizeof(reply_buffer), /* 在缓冲区容量内格式化日志，返回所需字符数供后续检查是否截断。 */
             "SYS,state=%s,team=%s,pos=%u,vision=%u,gyro=%u," /* 日志/协议格式字符串的一部分；与相邻字符串在编译时拼接，% 占位符由后续实参填入。 */
             /* 日志/协议格式字符串的一部分；与相邻字符串在编译时拼接，% 占位符由后续实参填入。 */
             "rpy=%.1f/%.1f/%.1f,enc=%ld/%ld,tim=%u/%u,ab=%u/%u,spd=%d/%d,"
             /* 日志/协议格式字符串的一部分；与相邻字符串在编译时拼接，% 占位符由后续实参填入。 */
             "set=%.1f/%.1f,pwm=%d/%d,servo=%u/%u/%u,ctrl=UART,last=%s\r\n",
             task_state_name(task.state), task.team == TASK_TEAM_RED ? "RED" : "BLUE", /* 把状态枚举转换成日志中的可读英文名称。 */
             /*
              * 继续上一行的参数或运算：任务上下文，保存状态、队伍、物块类别和载货信息；地图起点编号，
              * 范围 1～4；是否收到与当前队伍匹配的 READY 确认。
              */
             (unsigned int)task.start_position, (unsigned int)task.vision_ready,
             /*
              * 继续上一行的参数或运算：陀螺仪最新姿态结构体的只读指针；传感器最近是否有有效数据；
              * 横滚角或待转换的横滚原始值，见本函数转换处。
              */
             (unsigned int)gyro->online, (double)gyro->roll, (double)gyro->pitch,
             (double)gyro->yaw, (long)Encoder_Get_Left_Count(), /* 继续传入/计算上一表达式的参数：读取左轮累计有符号计数。 */
             (long)Encoder_Get_Right_Count(), /* 继续传入/计算上一表达式的参数：读取右轮累计有符号计数。 */
             (unsigned int)__HAL_TIM_GET_COUNTER(&htim3), /* 继续传入/计算上一表达式的参数：读取硬件计数器当前值。 */
             (unsigned int)__HAL_TIM_GET_COUNTER(&htim4), /* 继续传入/计算上一表达式的参数：读取硬件计数器当前值。 */
             /*
              * 继续上一行的参数或运算：左编码器 A/B 相当前电平组成的两位值；
              * 右编码器 A/B 相当前电平组成的两位值。
              */
             (unsigned int)left_ab, (unsigned int)right_ab,
             /*
              * 继续上一行的参数或运算：运动状态快照/共享状态，保存模式、目标、实测速率与 PWM；左轮实际轮速，
              * 计数/10 ms；右轮实际轮速，计数/10 ms。
              */
             (int)motion.left_speed, (int)motion.right_speed, (double)motion.left_target,
             /*
              * 继续上一行的参数或运算：运动状态快照/共享状态，保存模式、目标、实测速率与 PWM；右轮目标轮速，
              * 计数/10 ms；左轮有符号 PWM 指令，百分比。
              */
             (double)motion.right_target, (int)motion.left_pwm,
             (int)motion.right_pwm, /* 继续上一行的参数或运算：运动状态快照/共享状态，保存模式、目标、实测速率与 PWM；右轮有符号 PWM 指令，百分比。 */
             (unsigned int)PWM_Servo_Get_Pulse(SERVO_GRIPPER_LIFT), /* 继续传入/计算上一表达式的参数：读回软件设置的舵机脉宽；0 表示已关闭。 */
             (unsigned int)PWM_Servo_Get_Pulse(SERVO_GRIPPER_CLAW), /* 继续传入/计算上一表达式的参数：读回软件设置的舵机脉宽；0 表示已关闭。 */
             (unsigned int)PWM_Servo_Get_Pulse(SERVO_CAMERA_LIFT), /* 继续传入/计算上一表达式的参数：读回软件设置的舵机脉宽；0 表示已关闭。 */
             last_vision); /* 继续传入/计算上一表达式的参数：最近一条视觉消息。 */
    reply_pending = 1U; /* 将是否有回复等待串口空闲发送设为 1，表示已成立/已准备。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* 文本行命令必须以 @ 开头、换行结束；内部的数字和 +/- 不会触发舵机。
 * @PID,L,1,0.05,0      左轮 kp、ki、kd；R=右轮，A=两轮。
 * @GET                 查询当前 PID 参数；串口修改不写 Flash。
 * @PLOT,1              20 ms 输出六列数值；@PLOT,0 恢复完整信息。
 * 场地：@START 发车，! 即时停车，@ARM 在停车或故障后准备新一轮。 */
static void execute_line(void) /* 解析已收完整的文本命令，调用任务/调参/查询接口；下面是函数实现。 */
{ /* 开始解析已收完整的文本命令，调用任务/调参/查询接口的函数体。 */
    char *fields[6]; /* 保存/定义逗号分隔字段的起始地址数组。 */
    HAL_StatusTypeDef vision_status;

    /* TRY 是直通模式的开关；再次发送 TRY 退出，状态机保持停止。 */
    if (strcmp(command_line, "TRY") == 0)
    {
        if (vision_try_mode == 0U)
        {
            Task_Stop();
            monitor_enabled = 0U;
            vision_try_mode = 1U;
            reply("VISION TRY ON");
        }
        else
        {
            vision_try_mode = 0U;
            reply("VISION TRY OFF; SEND @ARM TO RESTORE");
        }
        return;
    }

    /* 直通模式中不解析普通调试命令，整行转给视觉板。 */
    if (vision_try_mode != 0U)
    {
        vision_status = Vision_Receiver_Send_Raw(command_line);
        if (vision_status == HAL_OK) reply("VISION TX OK");
        else if (vision_status == HAL_BUSY) reply("VISION TX BUSY; RETRY");
        else reply("VISION TX ERROR");
        return;
    }

    /*
     * 保存/定义数量或计数值，具体单位由本函数用途决定；初值来自 split_fields(正在拼装的调试命令文本, 逗号
     * 分隔字段的起始地址数组, 6)。
     */
    uint8_t count = split_fields(command_line, fields, 6);
    wheel_pid_gains_t gains; /* 保存/定义轮速 PID 的 kp、ki、kd 参数结构体。 */
    /*
     * 判断：数量/计数  等于  1U  并且  比较字符串(逗号分隔字段的起始地址数组[0], "START")  等于  0；
     * 字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    if (count == 1U && strcmp(fields[0], "START") == 0)
    { /* 开始此分支/循环/数据定义的代码块。 */
        reply(Task_Start_Mission() ? "MISSION START" : "ERR START: check @STATUS (state/vision/gyro)"); /* 格式化一条带换行的命令回复并标记待发送。 */
        return; /* 结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：数量/计数  等于  1U  并且  比较字符串(逗号分隔字段的起始地址数组[0], "ARM")  等于  0；
     * 字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    if (count == 1U && strcmp(fields[0], "ARM") == 0)
    { /* 开始此分支/循环/数据定义的代码块。 */
        reply(Task_Rearm() ? "WAIT_START" : "ERR ARM: must be STOPPED or ERROR"); /* 格式化一条带换行的命令回复并标记待发送。 */
        return; /* 结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：数量/计数  等于  1U  并且  比较字符串(逗号分隔字段的起始地址数组[0], "STOP")  等于  0；
     * 字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    if (count == 1U && strcmp(fields[0], "STOP") == 0)
    { /* 开始此分支/循环/数据定义的代码块。 */
        stop_mission(); /* 停止完整比赛任务并生成停车回复。 */
        return; /* 结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：数量/计数  等于  5  并且  比较字符串(逗号分隔字段的起始地址数组[0], "PID")  等于  0  并且；
     * 字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    if (count == 5 && strcmp(fields[0], "PID") == 0 &&
             /*
              * 继续组合条件：(比较字符串(逗号分隔字段的起始地址数组[1], "L")  等于  0  或者  比较字符串(逗
              * 号分隔字段的起始地址数组[1], "R")  等于  0  或者；与前面的条件一起决定是否进入分支。
              */
             (strcmp(fields[1], "L") == 0 || strcmp(fields[1], "R") == 0 ||
              strcmp(fields[1], "A") == 0) && /* 比较两个字符串；返回 0 才表示内容相等。 */
             parse_float(fields[2], &gains.kp) && parse_float(fields[3], &gains.ki) && /* 严格转换浮点命令参数，排除无效文本、溢出和非有限值。 */
             parse_float(fields[4], &gains.kd) && /* 严格转换浮点命令参数，排除无效文本、溢出和非有限值。 */
             /*
              * 继续组合条件：比例增益  大于或等于  0.0f  并且  比例增益  小于或等于  1000.0f  并且；
              * 与前面的条件一起决定是否进入分支。
              */
             gains.kp >= 0.0f && gains.kp <= 1000.0f &&
             /*
              * 继续组合条件：每次调用的积分增益  大于或等于  0.0f  并且  每次调用的积分增益  小于或等于
              * 1000.0f  并且；与前面的条件一起决定是否进入分支。
              */
             gains.ki >= 0.0f && gains.ki <= 1000.0f &&
             /*
              * 继续组合条件：对反馈变化量的微分增益  大于或等于  0.0f  并且  对反馈变化量的微分增益  小于
              * 或等于  1000.0f)；与前面的条件一起决定是否进入分支。
              */
             gains.kd >= 0.0f && gains.kd <= 1000.0f)
    { /* 开始此分支/循环/数据定义的代码块。 */
        /*
         * 判断：*逗号分隔字段的起始地址数组[1]  不等于  'R'；
         * 成立时：在临界区修改一侧轮速 PID 增益并清历史状态。
         */
        if (*fields[1] != 'R') Motion_Control_Set_PID(WHEEL_LEFT, &gains);
        /*
         * 判断：*逗号分隔字段的起始地址数组[1]  不等于  'L'；
         * 成立时：在临界区修改一侧轮速 PID 增益并清历史状态。
         */
        if (*fields[1] != 'L') Motion_Control_Set_PID(WHEEL_RIGHT, &gains);
        reply_gains(); /* 读取左右轮 PID 增益并生成查询回复。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：数量/计数  等于  1  并且  比较字符串(逗号分隔字段的起始地址数组[0], "GET")  等于  0；
     * 字符串比较返回 0 表示匹配；成立时：读取左右轮 PID 增益并生成查询回复；&& 要求相关条件同时成立。
     */
    else if (count == 1 && strcmp(fields[0], "GET") == 0) reply_gains();
    /*
     * 判断：数量/计数  等于  1  并且  比较字符串(逗号分隔字段的起始地址数组[0], "STATUS")  等于  0；
     * 字符串比较返回 0 表示匹配；成立时：采集任务、轮子、姿态、舵机和 IO 快照，生成 SYS 状态回复；
     * && 要求相关条件同时成立。
     */
    else if (count == 1 && strcmp(fields[0], "STATUS") == 0) reply_status();
    /*
     * 判断：数量/计数  等于  2  并且  比较字符串(逗号分隔字段的起始地址数组[0], "MON")  等于  0  并且；
     * 字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    else if (count == 2 && strcmp(fields[0], "MON") == 0 &&
             /*
              * 继续组合条件：(比较字符串(逗号分隔字段的起始地址数组[1], "0")  等于  0  或者  比较字符串(逗
              * 号分隔字段的起始地址数组[1], "1")  等于  0))；与前面的条件一起决定是否进入分支。
              */
             (strcmp(fields[1], "0") == 0 || strcmp(fields[1], "1") == 0))
    { /* 开始此分支/循环/数据定义的代码块。 */
        monitor_enabled = (uint8_t)(*fields[1] == '1'); /* 更新是否输出轮子监视数据；右侧计算为 (*逗号分隔字段的起始地址数组[1]  等于  '1')。 */
        encoder_count_tick = HAL_GetTick(); /* 重新开始累计编码器输出周期。 */
        encoder_speed_tick = HAL_GetTick(); /* 重新开始编码器速度输出周期。 */
        reply(monitor_enabled ? "MON ON" : "MON OFF"); /* 格式化一条带换行的命令回复并标记待发送。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：数量/计数  等于  2  并且  比较字符串(逗号分隔字段的起始地址数组[0], "PLOT")  等于  0  并且；
     * 字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    else if (count == 2 && strcmp(fields[0], "PLOT") == 0 &&
             /*
              * 继续组合条件：(比较字符串(逗号分隔字段的起始地址数组[1], "0")  等于  0  或者  比较字符串(逗
              * 号分隔字段的起始地址数组[1], "1")  等于  0))；与前面的条件一起决定是否进入分支。
              */
             (strcmp(fields[1], "0") == 0 || strcmp(fields[1], "1") == 0))
    { /* 开始此分支/循环/数据定义的代码块。 */
        /*
         * 更新绘图模式开关变量；是否实际输出取决于打印路径；
         * 右侧计算为 (*逗号分隔字段的起始地址数组[1]  等于  '1')。
         */
        plot_enabled = (uint8_t)(*fields[1] == '1');
        reply(plot_enabled ? "PLOT:Lset,Lspeed,Lpwm,Rset,Rspeed,Rpwm" : "PLOT OFF"); /* 格式化一条带换行的命令回复并标记待发送。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    else reply("ERR command"); /* 继续传入/计算上一表达式的参数：格式化一条带换行的命令回复并标记待发送。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void process_byte(uint8_t value) /* 处理即时停车、@ 起始符、换行以及命令字符累计；下面是函数实现。 */
{ /* 开始处理即时停车、@ 起始符、换行以及命令字符累计的函数体。 */
    command_last_byte_tick = HAL_GetTick(); /* 更新最近收到命令字节的时间，用于空闲结束一行；数据来源：读取上电以来的毫秒计数。 */
    if (vision_try_mode == 0U && value == '!') /* 正常模式下感叹号立即停车；直通模式下作为普通视觉字符。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        stop_mission(); /* 停止完整比赛任务并生成停车回复。 */
        in_line = discard_line = 1; /* 更新是否正在接收一条文本命令；右侧计算为 是否需要丢弃当前超长或损坏的行直到换行 = 1。 */
        line_length = 0; /* 清零当前命令/视觉行已累计的字节数，建立下一轮处理的初始状态。 */
        return; /* 结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    if (vision_try_mode == 0U && value == '@') /* @ 表示开始一条标准文本命令，后面的数字和符号作为命令内容收集。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        in_line = 1; /* 将是否正在接收一条文本命令设为 1，表示已成立/已准备。 */
        discard_line = line_length = 0; /* 更新是否需要丢弃当前超长或损坏的行直到换行；右侧计算为 当前命令/视觉行已累计的字节数 = 0。 */
        return; /* 结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    if (!in_line && vision_try_mode != 0U)
    {
        in_line = 1U;
        discard_line = line_length = 0U;
    }
    else if (!in_line && (value == 'T' || value == 't'))
    {
        /* 正常模式额外允许直接输入 TRY，不要求前面带 @。 */
        in_line = 1U;
        discard_line = line_length = 0U;
    }
    else if (!in_line) /* 判断：取反 是否正在接收一条文本命令；条件成立才执行对应语句或下一代码块。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        single_command(value); /* 解释无需换行的单字符停车命令。 */
        return; /* 结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    if (value == '\r' || value == '\n') /* 收到回车或换行就结束当前命令，准备交给 execute_line 解释。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        /*
         * 判断：取反 是否需要丢弃当前超长或损坏的行直到换行  并且  当前命令/视觉行已累计的字节数  不等于
         * 0U；&& 要求相关条件同时成立。
         */
        if (!discard_line && line_length != 0U)
        { /* 开始此分支/循环/数据定义的代码块。 */
            command_line[line_length] = '\0'; /* 更新正在拼装的调试命令文本；右侧计算为 '\0'。 */
            execute_line(); /* 解析已收完整的文本命令，调用任务/调参/查询接口。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        /*
         * 更新是否正在接收一条文本命令；右侧计算为 是否需要丢弃当前超长或损坏的行直到换行 = 当前命令/视觉
         * 行已累计的字节数 = 0。
         */
        in_line = discard_line = line_length = 0;
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    else if (!discard_line) /* 判断：取反 是否需要丢弃当前超长或损坏的行直到换行；条件成立才执行对应语句或下一代码块。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        /*
         * 判断：当前命令/视觉行已累计的字节数  小于  调试命令行缓冲区字节数 - 1U；
         * 成立时：更新正在拼装的调试命令文本；右侧计算为 (char)输入值。
         */
        if (line_length < DEBUG_LINE_SIZE - 1U) command_line[line_length++] = (char)value;
        else /* 前一个 if 条件不成立时执行下面的处理。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            discard_line = 1; /* 将是否需要丢弃当前超长或损坏的行直到换行设为 1，表示已成立/已准备。 */
            reply("ERR command too long"); /* 格式化一条带换行的命令回复并标记待发送。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Debug_Process(void) /* 主循环取命令字节、处理行结束/空闲、恢复接收并更新监视输出；下面是函数实现。 */
{ /* 开始主循环取命令字节、处理行结束/空闲、恢复接收并更新监视输出的函数体。 */
    uint8_t value; /* 保存/定义当前输入值或待处理字节。 */
    uint32_t primask; /* 保存/定义进入临界区之前的中断屏蔽状态。 */
    /*
     * 判断：USART2 接收是否需要重新挂接  不等于  0U  并且  RxState  等于  串口空闲状态；
     * 确认串口当前是否可操作；&& 要求相关条件同时成立。
     */
    if (rx_restart != 0U && huart2.RxState == HAL_UART_STATE_READY)
    { /* 开始此分支/循环/数据定义的代码块。 */
        rx_restart = 0U; /* 清零USART2 接收是否需要重新挂接，建立下一轮处理的初始状态。 */
        if (HAL_UART_Receive_IT(&huart2, &rx_it_byte, 1U) != HAL_OK) /* 挂接下一字节/指定长度的串口中断接收；根据 HAL 返回值判断是否成功并决定后续分支。 */
            rx_restart = 1U; /* 将USART2 接收是否需要重新挂接设为 1，表示已成立/已准备。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    if (rx_overflow) /* 判断：接收环形队列是否溢出；条件成立才执行对应语句或下一代码块。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        primask = __get_PRIMASK(); /* 更新进入临界区之前的中断屏蔽状态；数据来源：读取当前中断屏蔽状态，供临界区结束后恢复。 */
        __disable_irq(); /* 暂时屏蔽可屏蔽中断，防止共享数据被同时修改。 */
        rx_read = rx_write; /* 更新调试接收队列下一读位置；右侧计算为 调试接收队列下一写位置。 */
        rx_overflow = 0; /* 清零接收环形队列是否溢出，建立下一轮处理的初始状态。 */
        __set_PRIMASK(primask); /* 恢复之前保存的中断屏蔽状态。 */
        stop_mission(); /* 停止完整比赛任务并生成停车回复。 */
        in_line = discard_line = 1; /* 更新是否正在接收一条文本命令；右侧计算为 是否需要丢弃当前超长或损坏的行直到换行 = 1。 */
        line_length = 0; /* 清零当前命令/视觉行已累计的字节数，建立下一轮处理的初始状态。 */
        reply("ERR RX overflow; stopped"); /* 格式化一条带换行的命令回复并标记待发送。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    while (take_byte(&value)) process_byte(value); /* 只要本行条件成立就继续循环；当前输入值或待处理字节。 */
    /*
     * 判断：是否正在接收一条文本命令  不等于  0U  并且  是否需要丢弃当前超长或损坏的行直到换行  等于  0U
     * 并且  当前命令/视觉行已累计的字节数  不等于  0U  并且；&& 要求相关条件同时成立。
     */
    if (in_line != 0U && discard_line == 0U && line_length != 0U &&
        HAL_GetTick() - command_last_byte_tick >= DEBUG_COMMAND_IDLE_MS) /* 读取上电以来的毫秒计数。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        command_line[line_length] = '\0'; /* 更新正在拼装的调试命令文本；右侧计算为 '\0'。 */
        execute_line(); /* 解析已收完整的文本命令，调用任务/调参/查询接口。 */
        /*
         * 更新是否正在接收一条文本命令；右侧计算为 是否需要丢弃当前超长或损坏的行直到换行 = 当前命令/视觉
         * 行已累计的字节数 = 0U。
         */
        in_line = discard_line = line_length = 0U;
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Debug_Queue_Vision_Line(const char *line) /* 将一条视觉原文排入调试转发队列并记录最后一条；下面是函数实现。 */
{ /* 开始将一条视觉原文排入调试转发队列并记录最后一条的函数体。 */
#if VISION_DEBUG_OUTPUT /* 编译时选择此模式/条件；是否保留视觉消息的调试转发功能。 */
    /*
     * 保存/定义环形队列下一个位置，等于读指针时表示无可用槽位；
     * 初值来自 ((下一条视觉日志写位置 + 1U) % 视觉调试转发队列槽位数)。
     */
    uint8_t next = (uint8_t)((vision_write + 1U) % DEBUG_VISION_QUEUE_SIZE);

    if (next == vision_read) return; /* 判断：下一槽位  等于  下一条待转发视觉日志索引；成立时：结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    strncpy(vision_lines[vision_write], line, VISION_LINE_SIZE - 1U); /* 在指定长度内复制文本；后续需要确保字符串结束符。 */
    /*
     * 继续上一行的参数或运算：待转发到调试串口的视觉日志队列；下一条视觉日志写位置；
     * 一条视觉消息的最大存储字节数，包含字符串结束符。
     */
    vision_lines[vision_write][VISION_LINE_SIZE - 1U] = '\0';
    strncpy(last_vision_line, line, VISION_LINE_SIZE - 1U); /* 在指定长度内复制文本；后续需要确保字符串结束符。 */
    /*
     * 继续上一行的参数或运算：最近一条视觉原文，供 @STATUS 查询；一条视觉消息的最大存储字节数，
     * 包含字符串结束符。
     */
    last_vision_line[VISION_LINE_SIZE - 1U] = '\0';
    vision_write = next; /* 更新下一条视觉日志写位置；右侧计算为 下一槽位。 */
#else /* 编译时前述条件不成立，改用下面的备用/完整模式分支。 */
    (void)line; /* 此编译分支暂不使用 line，显式丢弃以避免未使用参数警告。 */
#endif /* 结束这一组条件编译或头文件重复包含保护。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* 所有 USART2 DMA 发送最终都经过这里，避免多个输出函数直接操作串口。 */
static uint8_t send_tx_buffer(int length)
{
    if (length <= 0 || length >= (int)sizeof(tx_buffer)) return 0U;
    if (huart2.gState != HAL_UART_STATE_READY) return 0U;

    return (uint8_t)(HAL_UART_Transmit_DMA(
        &huart2, (uint8_t *)tx_buffer, (uint16_t)length) == HAL_OK);
}

void Debug_Send_Command_Reply(void)
{
    int length;

    if (reply_pending == 0U || huart2.gState != HAL_UART_STATE_READY) return;
    length = snprintf(tx_buffer, sizeof(tx_buffer), "%s", reply_buffer);
    if (send_tx_buffer(length)) reply_pending = 0U;
}

void Debug_Send_Encoder_Count(void)
{
    int length;
    uint32_t now;

    if (monitor_enabled == 0U) return;
    if (huart2.gState != HAL_UART_STATE_READY) return;
    now = HAL_GetTick();
    if (now - encoder_count_tick < DEBUG_MONITOR_PERIOD_MS) return;

    length = snprintf(tx_buffer, sizeof(tx_buffer),
                      "ENC_COUNT,L=%ld,R=%ld\r\n",
                      (long)Encoder_Get_Left_Count(),
                      (long)Encoder_Get_Right_Count());
    if (send_tx_buffer(length)) encoder_count_tick = now;
}

void Debug_Send_Encoder_Speed(void)
{
    int length;
    int16_t left_speed;
    int16_t right_speed;
    float left_rpm;
    float right_rpm;
    uint32_t now;

    if (monitor_enabled == 0U) return;
    if (huart2.gState != HAL_UART_STATE_READY) return;
    now = HAL_GetTick();
    if (now - encoder_speed_tick < DEBUG_MONITOR_PERIOD_MS) return;

    left_speed = Encoder_Get_Left_Speed();
    right_speed = Encoder_Get_Right_Speed();
    left_rpm = (float)left_speed * WHEEL_RPM_TIMEBASE / WHEEL_LEFT_COUNTS_PER_REV;
    right_rpm = (float)right_speed * WHEEL_RPM_TIMEBASE / WHEEL_RIGHT_COUNTS_PER_REV;
    length = snprintf(tx_buffer, sizeof(tx_buffer),
                      "ENC_SPEED,L=%d,R=%d,RPM_L=%.2f,RPM_R=%.2f\r\n",
                      (int)left_speed, (int)right_speed, left_rpm, right_rpm);
    if (send_tx_buffer(length)) encoder_speed_tick = now;
}

void Debug_Send_Motor_State(void)
{
    static uint32_t motor_state_tick;
    uint32_t now;
    motion_state_t motion;
    int length;

    if (monitor_enabled == 0U) return;
    now = HAL_GetTick();
    if (now - motor_state_tick < DEBUG_MONITOR_PERIOD_MS) return;
    if (huart2.gState != HAL_UART_STATE_READY) return;

    Motion_Control_Get_State(&motion);
    length = snprintf(tx_buffer, sizeof(tx_buffer),
                      DEBUG_STRINGIFY(MOTOR,set=%.1f/%.1f,spd=%d/%d,pwm=%d/%d,boost=%u/%u%c%c),
                      (double)motion.left_target, (double)motion.right_target,
                      (int)motion.left_speed, (int)motion.right_speed,
                      (int)motion.left_pwm, (int)motion.right_pwm,
                      (unsigned int)motion.left_boost,
                      (unsigned int)motion.right_boost, (int)'\r', (int)'\n');
    if (send_tx_buffer(length)) motor_state_tick = now;
}

void Debug_Send_Position(void)
{
    int length;
    uint32_t now;
    task_context_t task;

    if (huart2.gState != HAL_UART_STATE_READY) return;
    now = HAL_GetTick();
    if (now - position_tick < MISSION_DEBUG_PERIOD_MS) return;

    Task_State_Machine_Get_Context(&task);
    length = snprintf(tx_buffer, sizeof(tx_buffer),
                      "POS,X=%.0f,Y=%.0f\r\n",
                      (double)task.x_mm, (double)task.y_mm);
    if (send_tx_buffer(length)) position_tick = now;
}
void Debug_Send_Mission_Log(void)
{
    int length;

    /* MON 模式用于单独观察编码器，主动丢弃其他任务日志。 */
    if (monitor_enabled != 0U)
    {
        mission_read = mission_write;
        return;
    }
    if (mission_read == mission_write) return;
    if (huart2.gState != HAL_UART_STATE_READY) return;

    length = snprintf(tx_buffer, sizeof(tx_buffer), "%s\r\n",
                      mission_lines[mission_read]);
    if (send_tx_buffer(length))
        mission_read = (uint8_t)((mission_read + 1U) % DEBUG_MISSION_QUEUE_SIZE);
}

/* 主控发往视觉的命令使用 V_TX, 前缀；与视觉回传的 V, 区分。 */
void Debug_Send_Vision_Command(void)
{
#if VISION_DEBUG_OUTPUT
    int length;

    if (huart2.gState != HAL_UART_STATE_READY) return;
    if (vision_command_pending == 0U)
        vision_command_pending = Vision_Receiver_Poll_Tx(
            vision_command_line, sizeof(vision_command_line));
    if (vision_command_pending == 0U) return;

    length = snprintf(tx_buffer, sizeof(tx_buffer), "V_TX,%s\r\n",
                      vision_command_line);
    if (send_tx_buffer(length)) vision_command_pending = 0U;
#endif
}

void Debug_Send_Vision_Log(void)
{
#if VISION_DEBUG_OUTPUT
    int length;

    /* MON 模式只看编码器，不影响视觉板与任务状态机之间的通信。 */
    if (monitor_enabled != 0U)
    {
        vision_read = vision_write;
        return;
    }
    if (vision_read == vision_write || huart2.gState != HAL_UART_STATE_READY) return;

    length = snprintf(tx_buffer, sizeof(tx_buffer), "V,%s\r\n",
                      vision_lines[vision_read]);
    if (send_tx_buffer(length))
        vision_read = (uint8_t)((vision_read + 1U) % DEBUG_VISION_QUEUE_SIZE);
#endif
}


