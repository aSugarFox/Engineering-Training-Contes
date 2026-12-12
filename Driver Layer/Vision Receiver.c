/*
 * 模块简介：驱动层：视觉串口协议
 * 职责：通过 USART6 循环 DMA 收集字节，以换行分帧并排队；主循环把文本转换为 vision_message_t。
 * 输入与输出：接收 READY、TARGET、NO_TARGET、GRAB_RESULT、ERROR；TARGET 的 x/y 是图像像素，不是地图毫米。
 * 调用时机与链路：中断回调只收集文本；状态机调用 Poll 取消息，并通过 Send 系列接口向视觉板发送命令。
 * 阅读要点：本模块不执行图像识别或选择物块；调试日志的 V, 前缀由 Debug 添加，
 * 接收协议本身从 TARGET 等字段开始。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "Vision Receiver.h" /* 引入驱动层：视觉串口协议的声明和类型；包含头文件本身不会执行函数。 */
#include "usart.h" /* 引入外设配置：串口与 DMA的声明和类型；包含头文件本身不会执行函数。 */
#include <errno.h> /* 引入数字转换错误码 errno/ERANGE；包含头文件本身不会执行函数。 */
#include <stdlib.h> /* 引入字符串转整数/浮点数接口；包含头文件本身不会执行函数。 */
#include <string.h> /* 引入字符串比较和内存复制/清零接口；包含头文件本身不会执行函数。 */

#define VISION_RX_SIZE       128U /* 视觉循环 DMA 缓冲区字节数；编译时常量，不会在运行时自动变化。 */
#define VISION_LINE_QUEUE    8U /* 视觉完整消息队列槽位数，环形队列保留一格区分空满；编译时常量，不会在运行时自动变化。 */
#define VISION_TX_SIZE       VISION_LINE_SIZE /* 允许视觉测试模式转发一整行命令。 */
#define VISION_TX_LOG_QUEUE  8U /* 保存最近成功启动发送的命令，供调试串口转发。 */

static uint8_t rx_buffer[VISION_RX_SIZE]; /* 保存/定义DMA 接收缓冲区，由硬件持续写入字节。 */
static uint16_t rx_position; /* 保存/定义软件已经处理到的 DMA 缓冲区位置。 */
static char lines[VISION_LINE_QUEUE][VISION_LINE_SIZE]; /* 保存/定义视觉接收的完整文本行队列。 */
static volatile uint8_t line_read, line_write; /* 保存/定义下一条待读取视觉消息的队列索引；下一条视觉消息的写入槽位。 */
static uint8_t line_length, discard_line; /* 保存/定义当前命令/视觉行已累计的字节数；是否需要丢弃当前超长或损坏的行直到换行。 */
static uint8_t tx_buffer[VISION_TX_SIZE]; /* 保存/定义DMA 发送使用的持久缓冲区，发送完成前不能复用。 */
static char tx_log_lines[VISION_TX_LOG_QUEUE][VISION_LINE_SIZE]; /* 命令副本，不占用视觉 DMA 缓冲区。 */
static uint8_t tx_log_read, tx_log_write; /* 发送记录队列的读写位置；只在主循环使用。 */

void Vision_Receiver_Init(void) /* 启动 USART6 循环 DMA 接收视觉字节；下面是函数实现。 */
{ /* 开始启动 USART6 循环 DMA 接收视觉字节的函数体。 */
    /* 启动串口 DMA 接收并允许空闲事件通知软件处理新数据；此处显式忽略返回值，失败不会在本行处理。 */
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart6, rx_buffer, sizeof(rx_buffer));
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void receive_byte(uint8_t value) /* 收集一个视觉字符，遇换行发布完整消息到队列；下面是函数实现。 */
{ /* 开始收集一个视觉字符，遇换行发布完整消息到队列的函数体。 */
    uint8_t next; /* 保存/定义环形队列下一个位置，等于读指针时表示无可用槽位。 */

    if (value == '\n') /* 换行表示一条视觉消息结束，尝试把已收文本发布到队列。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        if (!discard_line && line_length != 0U) /* 只发布未损坏且非空的消息，超长行和空行不作为有效文本入队。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            next = (uint8_t)((line_write + 1U) % VISION_LINE_QUEUE); /* 计算下一写槽位；取余实现到队列末尾后回绕。 */
            if (next != line_read) /* 下一写位置没有追上读位置，说明队列还有空间。 */
            { /* 开始此分支/循环/数据定义的代码块。 */
                lines[line_write][line_length] = '\0'; /* 在消息末尾补 C 字符串结束符，供后续 strcmp 和分字段解析使用。 */
                __DMB(); /* 保证此前内存读写先完成，再公布队列索引或读取 DMA 数据。 */
                line_write = next; /* 文本内容准备好后再公布新写指针，让主循环可以取到整条消息。 */
            } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        line_length = discard_line = 0U; /* 本行结束，清除长度和丢弃标记，准备接收下一行。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    else if (value != '\r' && !discard_line) /* 普通字符分支忽略回车；当前行已标为丢弃时不继续累计。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        /*
         * 判断：输入值  不等于  0U  并且  当前命令/视觉行已累计的字节数  小于  一条视觉消息的最大存储字节
         * 数 - 1U；&& 要求相关条件同时成立。
         */
        if (value != 0U && line_length < VISION_LINE_SIZE - 1U)
            lines[line_write][line_length++] = (char)value; /* 把字符放入当前行，再增加长度；此时尚未公布完整消息。 */
        else /* 前一个 if 条件不成立时执行下面的处理。 */
            discard_line = 1U; /* 将是否需要丢弃当前超长或损坏的行直到换行设为 1，表示已成立/已准备。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Vision_Receiver_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size) /* 按 DMA 实际写位置取出新字节，避免重复处理事件位置；下面是函数实现。 */
{ /* 开始按 DMA 实际写位置取出新字节，避免重复处理事件位置的函数体。 */
    uint16_t position; /* 保存/定义拨码起点编号或 DMA 当前写位置，见赋值来源。 */

    if (huart != &huart6) return; /* 判断：HAL 回调传入的串口句柄  不等于  &huart6；成立时：结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    (void)size; /* 此编译分支暂不使用 size，显式丢弃以避免未使用参数警告。 */
    /* Read the live DMA cursor because IDLE and DMA events can be pending together. */
    position = (uint16_t)(VISION_RX_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx)); /* 总缓冲大小减 DMA 剩余计数，得到当前实际写位置，避免使用过期事件位置。 */
    if (position >= VISION_RX_SIZE) position = 0U; /* DMA 刚好完成一圈时把末尾位置规范到环形起点 0。 */
    __DMB(); /* 保证此前内存读写先完成，再公布队列索引或读取 DMA 数据。 */
    while (rx_position != position) /* 只要软件读取位置还没追上硬件写位置，就还有新字节需要处理。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        receive_byte(rx_buffer[rx_position]); /* 收集一个视觉字符，遇换行发布完整消息到队列。 */
        rx_position = (uint16_t)((rx_position + 1U) % VISION_RX_SIZE); /* 软件读取游标前进一字节，末尾通过取余绕回开头。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Vision_Receiver_ErrorCallback(UART_HandleTypeDef *huart) /* 丢弃当前不完整视觉行，等待后续换行重新同步；下面是函数实现。 */
{ /* 开始丢弃当前不完整视觉行，等待后续换行重新同步的函数体。 */
    if (huart != &huart6) return; /* 判断：HAL 回调传入的串口句柄  不等于  &huart6；成立时：结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    line_length = 0U; /* 清零当前命令/视觉行已累计的字节数，建立下一轮处理的初始状态。 */
    discard_line = 1U; /* 将是否需要丢弃当前超长或损坏的行直到换行设为 1，表示已成立/已准备。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t split_fields(char *line, char **fields, uint8_t capacity) /* 把逗号替换为字符串结束符，记录各字段起始地址；下面是函数实现。 */
{ /* 开始把逗号替换为字符串结束符，记录各字段起始地址的函数体。 */
    uint8_t count = 1U; /* 保存/定义数量或计数值，具体单位由本函数用途决定；初值来自 1U。 */

    fields[0] = line; /* 更新逗号分隔字段的起始地址数组；右侧计算为 正在拆分、组装或排队的一条文本。 */
    while (*line != '\0') /* 只要本行条件成立就继续循环；正在拆分、组装或排队的一条文本。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        if (*line == ',') /* 判断：*正在拆分、组装或排队的一条文本  等于  ','；条件成立才执行对应语句或下一代码块。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            /*
             * 判断：数量/计数  等于  字段/数组允许的最大容量；成立时：返回 0，
             * 表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。
             */
            if (count == capacity) return 0U;
            *line = '\0'; /* 更新正在拆分、组装或排队的一条文本；右侧计算为 '\0'。 */
            fields[count++] = line + 1; /* 更新逗号分隔字段的起始地址数组；右侧计算为 正在拆分、组装或排队的一条文本 + 1。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        ++line; /* 递增正在拆分、组装或排队的一条文本，供下一次处理使用。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    return count; /* 向调用者返回数量或计数值，具体单位由本函数用途决定。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static vision_target_kind_t parse_kind(const char *text) /* 把 BLOCK/ZONE 文本转换为物块/安全区枚举；下面是函数实现。 */
{ /* 开始把 BLOCK/ZONE 文本转换为物块/安全区枚举的函数体。 */
    /*
     * 判断：比较字符串(用于匹配或转换的字符串, "BLOCK")  等于  0；字符串比较返回 0 表示匹配；
     * 成立时：向调用者返回物块目标。
     */
    if (strcmp(text, "BLOCK") == 0) return VISION_KIND_BLOCK;
    /*
     * 判断：比较字符串(用于匹配或转换的字符串, "ZONE")  等于  0；字符串比较返回 0 表示匹配；
     * 成立时：向调用者返回安全区目标。
     */
    if (strcmp(text, "ZONE") == 0) return VISION_KIND_ZONE;
    return VISION_KIND_NONE; /* 向调用者返回未指定有效目标种类。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t parse_number(const char *text, int32_t *output) /* 严格把十进制文本转换为 int32，拒绝多余字符和溢出；下面是函数实现。 */
{ /* 开始严格把十进制文本转换为 int32，拒绝多余字符和溢出的函数体。 */
    char *end; /* 保存/定义数字转换后第一个未被解析字符的地址。 */
    long value; /* 保存/定义当前输入值或待处理字节。 */

    errno = 0; /* 清零errno，建立下一轮处理的初始状态。 */
    value = strtol(text, &end, 10); /* 更新当前输入值或待处理字节；数据来源：把十进制文本转换为有符号长整数并保留停止位置。 */
    /*
     * 判断：数字转换后第一个未被解析字符的地址  等于  用于匹配或转换的字符串  或者  *数字转换后第一个未被
     * 解析字符的地址  不等于  '\0'  或者  数字转换错误码  等于  数值范围错误  或者；
     * || 表示满足其中一个条件即可。
     */
    if (end == text || *end != '\0' || errno == ERANGE ||
        value < INT32_MIN || value > INT32_MAX) /* 继续组合条件：输入值  小于  INT32_MIN  或者  输入值  大于  INT32_MAX)；与前面的条件一起决定是否进入分支。 */
        return 0U; /* 返回 0，表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。 */
    *output = (int32_t)value; /* 更新算法输出值或用于写出结果的指针；右侧计算为 输入值。 */
    return 1U; /* 返回 1，表示此检查成立/动作完成/已取得数据；由调用者进入对应后续流程。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void parse_line(char *line, vision_message_t *message) /* 按字段数量和关键字解析视觉协议类型及数据；下面是函数实现。 */
{ /* 开始按字段数量和关键字解析视觉协议类型及数据的函数体。 */
    char *fields[8]; /* 最长消息是 GRAB_RESULT 加 6 个数据字段。 */
    /*
     * 保存/定义数量或计数值，具体单位由本函数用途决定；初值来自 split_fields(正在拆分、组装或排队的一条文
     * 本, 逗号分隔字段的起始地址数组, 5U)。
     */
    uint8_t count = split_fields(line, fields, 8U);
    const char *text = NULL; /* 保存/定义用于匹配或转换的字符串；初值来自 空指针。 */

    /*
     * 判断：数量/计数  等于  2U  并且  比较字符串(逗号分隔字段的起始地址数组[0], "READY")  等于  0  并且；
     * 字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    if (count == 2U && strcmp(fields[0], "READY") == 0 &&
        /*
         * 继续组合条件：(比较字符串(逗号分隔字段的起始地址数组[1], "RED")  等于  0  或者  比较字符串(逗号
         * 分隔字段的起始地址数组[1], "BLUE")  等于  0))；与前面的条件一起决定是否进入分支。
         */
        (strcmp(fields[1], "RED") == 0 || strcmp(fields[1], "BLUE") == 0))
    { /* 开始此分支/循环/数据定义的代码块。 */
        message->type = VISION_MSG_READY; /* 更新物块类别或消息类型；右侧计算为 “视觉队伍设置已确认”。 */
        text = fields[1]; /* 更新用于匹配或转换的字符串；右侧计算为 逗号分隔字段的起始地址数组[1]。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：数量/计数  等于  5U  并且  比较字符串(逗号分隔字段的起始地址数组[0], "TARGET")  等于  0；
     * 字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    else if (count == 5U && strcmp(fields[0], "TARGET") == 0)
    { /* 开始此分支/循环/数据定义的代码块。 */
        message->kind = parse_kind(fields[1]); /* 更新视觉目标是物块还是安全区；数据来源：把 BLOCK/ZONE 文本转换为物块/安全区枚举。 */
        if (message->kind != VISION_KIND_NONE && /* 判断：视觉目标种类  不等于  “未指定有效目标种类”  并且；&& 要求相关条件同时成立。 */
            parse_number(fields[2], &message->x) && /* 严格把十进制文本转换为 int32，拒绝多余字符和溢出。 */
            parse_number(fields[3], &message->y) && *fields[4] != '\0') /* 严格把十进制文本转换为 int32，拒绝多余字符和溢出。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            message->type = VISION_MSG_TARGET; /* 更新物块类别或消息类型；右侧计算为 “视觉检测到目标”。 */
            text = fields[4]; /* 更新用于匹配或转换的字符串；右侧计算为 逗号分隔字段的起始地址数组[4]。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：数量/计数  等于  2U  并且  比较字符串(逗号分隔字段的起始地址数组[0], "NO_TARGET")  等于  0；
     * 字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    else if (count == 2U && strcmp(fields[0], "NO_TARGET") == 0)
    { /* 开始此分支/循环/数据定义的代码块。 */
        message->kind = parse_kind(fields[1]); /* 更新视觉目标是物块还是安全区；数据来源：把 BLOCK/ZONE 文本转换为物块/安全区枚举。 */
        /*
         * 判断：视觉目标种类  不等于  “未指定有效目标种类”；成立时：更新物块类别或消息类型；
         * 右侧计算为 “视觉本次未检测到目标”。
         */
        if (message->kind != VISION_KIND_NONE) message->type = VISION_MSG_NO_TARGET;
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：(数量/计数  等于  2U  或者  数量/计数  等于  3U)  并且  比较字符串(逗号分隔字段的起始地址数组[
     * 0], "GRAB_RESULT")  等于  0；字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    else if ((count == 2U || count == 3U || count == 7U) &&
             strcmp(fields[0], "GRAB_RESULT") == 0)
    { /* 开始此分支/循环/数据定义的代码块。 */
        /*
         * 判断：比较字符串(逗号分隔字段的起始地址数组[1], "true")  等于  0；字符串比较返回 0 表示匹配；
         * 成立时：更新最新视觉抓取结果枚举；右侧计算为 “视觉报告抓取合规”。
         */
        if (strcmp(fields[1], "true") == 0) message->grab_result = VISION_GRAB_TRUE;
        /*
         * 判断：比较字符串(逗号分隔字段的起始地址数组[1], "fail")  等于  0；字符串比较返回 0 表示匹配；
         * 成立时：更新最新视觉抓取结果枚举；右侧计算为 “视觉报告抓取失败”。
         */
        else if (strcmp(fields[1], "fail") == 0) message->grab_result = VISION_GRAB_FAIL;
        /*
         * 判断：比较字符串(逗号分隔字段的起始地址数组[1], "over")  等于  0；字符串比较返回 0 表示匹配；
         * 成立时：更新最新视觉抓取结果枚举；右侧计算为 “视觉报告抓取超量或不合规”。
         */
        else if (strcmp(fields[1], "over") == 0) message->grab_result = VISION_GRAB_OVER;
        if (message->grab_result != VISION_GRAB_NONE)
        {
            if (count == 2U)
                message->type = VISION_MSG_GRAB_RESULT;
            else if (count == 3U && parse_number(fields[2], &message->count))
                message->type = VISION_MSG_GRAB_RESULT;
            else if (count == 7U &&
                     parse_number(fields[2], &message->count) &&
                     parse_number(fields[3], &message->normal_count) &&
                     parse_number(fields[4], &message->core_count) &&
                     parse_number(fields[5], &message->injured_count) &&
                     parse_number(fields[6], &message->danger_count))
                message->type = VISION_MSG_GRAB_RESULT;
        }
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：数量/计数  等于  2U  并且  比较字符串(逗号分隔字段的起始地址数组[0], "ERROR")  等于  0  并且
     * *逗号分隔字段的起始地址数组[1]  不等于  '\0'；字符串比较返回 0 表示匹配；&& 要求相关条件同时成立。
     */
    else if (count == 2U && strcmp(fields[0], "ERROR") == 0 && *fields[1] != '\0')
    { /* 开始此分支/循环/数据定义的代码块。 */
        message->type = VISION_MSG_ERROR; /* 更新物块类别或消息类型；右侧计算为 “视觉端报告的错误”。 */
        text = fields[1]; /* 更新用于匹配或转换的字符串；右侧计算为 逗号分隔字段的起始地址数组[1]。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    /* 判断：用于匹配或转换的字符串  不等于  空指针；成立时：在指定长度内复制文本；后续需要确保字符串结束符。 */
    if (text != NULL) strncpy(message->text, text, sizeof(message->text) - 1U);
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

uint8_t Vision_Receiver_Poll(vision_message_t *message) /* 从视觉队列取出并解析一条消息；有消息返回 1；下面是函数实现。 */
{ /* 开始从视觉队列取出并解析一条消息；有消息返回 1的函数体。 */
    char line[VISION_LINE_SIZE]; /* 保存/定义正在拆分、组装或排队的一条文本。 */
    uint8_t index = line_read; /* 保存/定义当前读取的队列槽位；初值来自 下一条待读取视觉消息的队列索引。 */

    if (huart6.RxState == HAL_UART_STATE_READY && /* 判断：RxState  等于  串口空闲状态  并且；确认串口当前是否可操作；&& 要求相关条件同时成立。 */
        huart6.hdmarx->State == HAL_DMA_STATE_READY) /* 继续组合条件：State  等于  DMA 空闲状态)；与前面的条件一起决定是否进入分支。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        rx_position = 0U; /* 清零软件已经处理到的 DMA 缓冲区位置，建立下一轮处理的初始状态。 */
        Vision_Receiver_Init(); /* 启动 USART6 循环 DMA 接收视觉字节。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    /*
     * 判断：当前读取的队列槽位  等于  下一条视觉消息的写入槽位；成立时：返回 0，
     * 表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。
     */
    if (index == line_write) return 0U;
    __DMB(); /* 保证此前内存读写先完成，再公布队列索引或读取 DMA 数据。 */
    memset(message, 0, sizeof(*message)); /* 按指定字节值初始化整段内存；这里通常用 0 清空状态。 */
    message->count = -1; /* 默认数量未知；协议没有带数量时保持 -1，不能当作已经成功抓到一个。 */
    message->normal_count = -1;
    message->core_count = -1;
    message->injured_count = -1;
    message->danger_count = -1;
    strcpy(message->raw, lines[index]); /* 先保留完整原始文本，供调试转发和故障分析。 */
    __DMB(); /* 保证此前内存读写先完成，再公布队列索引或读取 DMA 数据。 */
    line_read = (uint8_t)((index + 1U) % VISION_LINE_QUEUE); /* 原文复制完成后释放此队列槽位，让接收回调可以继续入队。 */
    strcpy(line, message->raw); /* 复制一份可修改文本，后面的分字段会把逗号改成零字符。 */
    parse_line(line, message); /* 解析类型、种类、坐标、标签或抓取数量，写回结构化消息。 */
    return 1U; /* 返回 1，表示此检查成立/动作完成/已取得数据；由调用者进入对应后续流程。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* 取出一条主控发往视觉的记录；读取记录不会重新发送视觉命令。 */
uint8_t Vision_Receiver_Poll_Tx(char *line, uint16_t size)
{
    if (line == NULL || size == 0U || tx_log_read == tx_log_write) return 0U;

    strncpy(line, tx_log_lines[tx_log_read], size - 1U);
    line[size - 1U] = '\0';
    tx_log_read = (uint8_t)((tx_log_read + 1U) % VISION_TX_LOG_QUEUE);
    return 1U;
}

/* 普通命令与 TRY 直通共用；只记录 HAL_OK，不把忙时重试当成已发送。 */
static HAL_StatusTypeDef transmit_buffer(uint16_t length)
{
    HAL_StatusTypeDef status;
    uint8_t next;
    uint16_t text_length = length;

    status = HAL_UART_Transmit_DMA(&huart6, tx_buffer, length);
    if (status != HAL_OK) return status;

    while (text_length > 0U &&
           (tx_buffer[text_length - 1U] == '\r' || tx_buffer[text_length - 1U] == '\n'))
        --text_length;
    if (text_length >= VISION_LINE_SIZE) text_length = VISION_LINE_SIZE - 1U;

    next = (uint8_t)((tx_log_write + 1U) % VISION_TX_LOG_QUEUE);
    /* 队列满时覆盖最旧的调试记录，不影响视觉发送。 */
    if (next == tx_log_read)
        tx_log_read = (uint8_t)((tx_log_read + 1U) % VISION_TX_LOG_QUEUE);
    memcpy(tx_log_lines[tx_log_write], tx_buffer, text_length);
    tx_log_lines[tx_log_write][text_length] = '\0';
    tx_log_write = next;
    return status; /* 仅表示 DMA 已启动，视觉是否收到仍看回传消息。 */
}

static HAL_StatusTypeDef send_line(const char *line) /* 把视觉命令复制到持久缓冲区后通过 DMA 发送，串口忙则返回 HAL_BUSY；下面是函数实现。 */
{ /* 开始把视觉命令复制到持久缓冲区后通过 DMA 发送，串口忙则返回 HAL_BUSY的函数体。 */
    uint16_t length = (uint16_t)strlen(line); /* 保存/定义格式化输出长度；负数表示格式化失败；初值来自 strlen(正在拆分、组装或排队的一条文本)。 */

    if (huart6.gState != HAL_UART_STATE_READY) return HAL_BUSY; /* 上一条视觉命令仍在发送时不覆盖缓冲区，通知调用者稍后再试。 */
    if (length > sizeof(tx_buffer)) return HAL_ERROR; /* 判断：格式化输出长度  大于  sizeof(DMA 发送使用的持久缓冲区)；成立时：向调用者返回HAL_ERROR。 */

    memcpy(tx_buffer, line, length); /* 复制到模块持久发送缓冲区，保证函数返回后 DMA 仍能读到有效数据。 */
    return transmit_buffer(length); /* 启动异步发送并记录命令；HAL_OK 不代表视觉板已确认执行。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

HAL_StatusTypeDef Vision_Receiver_Send_Team(uint8_t red) /* 向视觉板发送红队或蓝队设置；下面是函数实现。 */
{ /* 开始向视觉板发送红队或蓝队设置的函数体。 */
    return send_line(red ? "TEAM,RED\n" : "TEAM,BLUE\n"); /* 按条件选择返回值；?: 左侧条件为真取冒号前的值，否则取冒号后的值。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

HAL_StatusTypeDef Vision_Receiver_Send_Find_Block(void) { return send_line("FIND_BLOCK\n"); } /* 请求视觉板进入物块识别/搜索输出；本行同时给出封装实现。 */
HAL_StatusTypeDef Vision_Receiver_Send_Check_Grab(void) { return send_line("CHECK_GRAB\n"); } /* 请求视觉板检查夹爪内物块及数量；本行同时给出封装实现。 */
/* 请求寻找安全区；当前正常运送状态链没有调用此接口；本行同时给出封装实现。 */
HAL_StatusTypeDef Vision_Receiver_Send_Find_Zone(void) { return send_line("FIND_ZONE\n"); }
HAL_StatusTypeDef Vision_Receiver_Send_Place_Ok(void) { return send_line("PLACE_OK\n"); } /* 通知视觉板本次运送已被任务逻辑判定完成；本行同时给出封装实现。 */
HAL_StatusTypeDef Vision_Receiver_Send_Stop(void) { return send_line("STOP\n"); } /* 请求视觉板停止当前工作流程；本行同时给出封装实现。 */
HAL_StatusTypeDef Vision_Receiver_Send_Reset(void) { return send_line("RESET\n"); } /* 请求视觉板重置协议状态，随后重新设置队伍；本行同时给出封装实现。 */

HAL_StatusTypeDef Vision_Receiver_Send_Raw(const char *line)
{
    uint16_t length;

    if (line == NULL || *line == '\0') return HAL_ERROR;
    if (huart6.gState != HAL_UART_STATE_READY) return HAL_BUSY;

    length = (uint16_t)strlen(line);
    if (length + 1U > sizeof(tx_buffer)) return HAL_ERROR;

    memcpy(tx_buffer, line, length);
    tx_buffer[length++] = '\n';
    return transmit_buffer(length);
}
