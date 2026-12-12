/*
 * 模块简介：驱动层：按键与辅助输入
 * 职责：读取 PC13 红队、PE4 蓝队、PF5 发车按键以及四位起点拨码。
 * 输入与输出：输入为 GPIO 电平；输出为位掩码，某一位为 1 表示对应按键按下或拨码开启。
 * 调用时机与链路：Application_Update 每轮调用 Other_Update；任务状态机读取稳定值并识别新按下的边沿。
 * 阅读要点：起点拨码只允许开启一个；队伍由任务层记忆，运行时锁定选择。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "Other.h" /* 引入驱动层：按键与辅助输入的声明和类型；包含头文件本身不会执行函数。 */
#include "Driver Configuration.h" /* 引入驱动层参数：硬件接线的声明和类型；包含头文件本身不会执行函数。 */

typedef struct /* 定义结构体类型，把相关状态字段组织在一起供模块传递和保存。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    GPIO_TypeDef *port; /* 保存/定义GPIO 端口地址。 */
    uint16_t pin; /* 保存/定义GPIO 引脚位掩码。 */
} input_pin_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

static const input_pin_t switch_pins[] = /* 保存/定义四个拨码开关的端口和引脚表；初值由下面的初始化表提供。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    {DIP_SWITCH_1_PORT, DIP_SWITCH_1_PIN}, /* 静态通道表的一条配置：依次记录对应硬件句柄/端口、通道/引脚及需要的参数。 */
    {DIP_SWITCH_2_PORT, DIP_SWITCH_2_PIN}, /* 静态通道表的一条配置：依次记录对应硬件句柄/端口、通道/引脚及需要的参数。 */
    {DIP_SWITCH_3_PORT, DIP_SWITCH_3_PIN}, /* 静态通道表的一条配置：依次记录对应硬件句柄/端口、通道/引脚及需要的参数。 */
    {DIP_SWITCH_4_PORT, DIP_SWITCH_4_PIN} /* 静态通道表的一条配置：依次记录对应硬件句柄/端口、通道/引脚及需要的参数。 */
}; /* 结束当前结构体、枚举或静态数组定义。 */

static const input_pin_t button_pins[] =
{
    {BUTTON_TEAM_RED_PORT, BUTTON_TEAM_RED_PIN},   // PC13：红队
    {BUTTON_TEAM_BLUE_PORT, BUTTON_TEAM_BLUE_PIN}, // PE4：蓝队
    {BUTTON_GO_PORT, BUTTON_GO_PIN}               // PF5：发车
};

static uint8_t candidate_switches; /* 保存/定义等待消抖确认的新拨码值。 */
static uint8_t stable_switches; /* 保存/定义消抖后已经认可的拨码值。 */
static uint32_t switch_changed_tick; /* 保存/定义原始拨码最近变化的时间。 */
static uint8_t candidate_buttons; /* 保存/定义等待消抖确认的新按键值。 */
static uint8_t stable_buttons; /* 保存/定义消抖后已经认可的按键值。 */
static uint32_t button_changed_tick; /* 保存/定义原始按键最近变化的时间。 */

static uint8_t read_inputs(const input_pin_t *pins, uint8_t count, GPIO_PinState active_state) /* 依照有效电平把一组 GPIO 输入整理为位掩码；下面是函数实现。 */
{ /* 开始依照有效电平把一组 GPIO 输入整理为位掩码的函数体。 */
    uint8_t i, result = 0U; /* 保存/定义逐项处理数组/字节的循环下标；本次结果值或输出标记；初值来自 0U。 */

    for (i = 0U; i < count; ++i) /* 按索引遍历指定范围，每轮执行一次后面的循环体；逐项处理数组/字节的循环下标；数量或计数值，具体单位由本函数用途决定。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        /*
         * 判断：HAL_GPIO_ReadPin(待读取的一组引脚配置[索引 i].GPIO 端口地址, 待读取的一组引脚配置[索引 i].
         * GPIO 引脚位掩码)  等于  输入有效时对应的高/低电平；条件成立才执行对应语句或下一代码块。
         */
        if (HAL_GPIO_ReadPin(pins[i].port, pins[i].pin) == active_state)
            result |= (uint8_t)(1U << i); /* 设置对应标志位：本次结果值或输出标记；右侧计算为 (1U  小于  小于  索引 i)。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    return result; /* 向调用者返回本次结果值或输出标记。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t read_switches(void) /* 读取拨码引脚当前的原始电平组合；下面是函数实现。 */
{ /* 开始读取拨码引脚当前的原始电平组合的函数体。 */
    return read_inputs(switch_pins, /* 调用并返回结果：依照有效电平把一组 GPIO 输入整理为位掩码。 */
                       (uint8_t)(sizeof(switch_pins) / sizeof(switch_pins[0])), /* 继续上一行的参数或运算：四个拨码开关的端口和引脚表。 */
                       DIP_SWITCH_ON_STATE); /* 继续上一行的参数或运算：拨码有效电平；RESET 表示低电平有效。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t read_buttons(void) /* 读取三个按键的原始低电平有效状态；下面是函数实现。 */
{ /* 开始读取三个按键的原始低电平有效状态的函数体。 */
    return read_inputs(button_pins, /* 调用并返回结果：依照有效电平把一组 GPIO 输入整理为位掩码。 */
                       (uint8_t)(sizeof(button_pins) / sizeof(button_pins[0])), /* 继续上一行的参数或运算：三个按键的端口和引脚表。 */
                       GPIO_PIN_RESET); /* 按键采用低电平有效，读到 RESET 才把对应按键位设为 1。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void set_buzzer(uint8_t enabled) /* 根据开关参数设置蜂鸣器有效电平；下面是函数实现。 */
{ /* 开始根据开关参数设置蜂鸣器有效电平的函数体。 */
    /* 继续上一行的参数或运算：与有效电平相反的关闭电平；蜂鸣器开启时的有效电平。 */
    GPIO_PinState off = (BUZZER_ON_STATE == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, enabled ? BUZZER_ON_STATE : off); /* 设置指定 GPIO 输出高/低电平。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */


static void update_buttons(uint32_t now) /* 按消抖时间确认按键变化并处理标定按键；下面是函数实现。 */
{ /* 开始按消抖时间确认按键变化并处理标定按键的函数体。 */
    uint8_t current = read_buttons(); /* 保存/定义本次采样值或已有输出值；初值来自 read_buttons()。 */

    if (current != candidate_buttons) /* 判断：当前值  不等于  等待消抖确认的新按键值；条件成立才执行对应语句或下一代码块。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        candidate_buttons = current; /* 更新等待消抖确认的新按键值；右侧计算为 当前值。 */
        button_changed_tick = now; /* 更新原始按键最近变化的时间；右侧计算为 当前时间/计数快照。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：当前值  等于  消抖后已经认可的按键值  或者  当前时间/计数快照 - 原始按键最近变化的时间  小于
     * 按键新电平必须保持的确认时间；|| 表示满足其中一个条件即可。
     */
    if (current == stable_buttons || now - button_changed_tick < BUTTON_DEBOUNCE_MS)
        return; /* 结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */

    stable_buttons = current; /* 消抖时间已满足，正式接受新的稳定按键组合。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Other_Set_Start_Ready(uint8_t ready)
{
    /* 原理图 LED 接 3V3，PG3 输出低电平时点亮。 */
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_3, ready ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void Other_Init(void) /* 配置输入上拉、清空消抖状态并关闭蜂鸣器；下面是函数实现。 */
{ /* 开始配置输入上拉、清空消抖状态并关闭蜂鸣器的函数体。 */
    uint8_t i; /* 保存/定义逐项处理数组/字节的循环下标。 */
    GPIO_InitTypeDef gpio = {0}; /* 保存/定义GPIO 初始化参数结构体；初值来自 {0}。 */

    /* 先写高电平，再配置输出，准备灯上电默认熄灭。 */
    Other_Set_Start_Ready(0U);
    gpio.Pin = GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOG, &gpio);

    gpio.Mode = GPIO_MODE_INPUT; /* 外设工作模式：GPIO 输入/输出/复用，UART 收发或 DMA 正常/循环模式；本行设置为 GPIO_MODE_INPUT。 */
    gpio.Pull = GPIO_PULLUP; /* GPIO 上拉/下拉/无上下拉配置；本行设置为 GPIO_PULLUP。 */
    /*
     * 按索引遍历指定范围，每轮执行一次后面的循环体；逐项处理数组/字节的循环下标；
     * 四个拨码开关的端口和引脚表。
     */
    for (i = 0U; i < sizeof(switch_pins) / sizeof(switch_pins[0]); ++i)
    { /* 开始此分支/循环/数据定义的代码块。 */
        gpio.Pin = switch_pins[i].pin; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 switch_pins[i].pin。 */
        HAL_GPIO_Init(switch_pins[i].port, &gpio); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /* 按索引遍历指定范围，每轮执行一次后面的循环体；逐项处理数组/字节的循环下标；三个按键的端口和引脚表。 */
    for (i = 0U; i < sizeof(button_pins) / sizeof(button_pins[0]); ++i)
    { /* 开始此分支/循环/数据定义的代码块。 */
        gpio.Pin = button_pins[i].pin; /* 选择同一端口中需要配置的引脚，按位或可组合多个引脚；本行设置为 button_pins[i].pin。 */
        HAL_GPIO_Init(button_pins[i].port, &gpio); /* 把引脚模式、上下拉、输出速度和复用配置写入硬件。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    set_buzzer(0U); /* 根据开关参数设置蜂鸣器有效电平。 */
    candidate_switches = read_switches(); /* 更新等待消抖确认的新拨码值；数据来源：读取拨码引脚当前的原始电平组合。 */
    stable_switches = 0U; /* 清零消抖后已经认可的拨码值，建立下一轮处理的初始状态。 */
    switch_changed_tick = HAL_GetTick(); /* 更新原始拨码最近变化的时间；数据来源：读取上电以来的毫秒计数。 */
    candidate_buttons = read_buttons(); /* 更新等待消抖确认的新按键值；数据来源：读取三个按键的原始低电平有效状态。 */
    stable_buttons = candidate_buttons; /* 以上电时读到的状态作为初始值，避免开机时长按被当作新按下。 */
    button_changed_tick = HAL_GetTick(); /* 更新原始按键最近变化的时间；数据来源：读取上电以来的毫秒计数。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Other_Update(void) /* 按毫秒时间更新拨码与按键消抖状态；下面是函数实现。 */
{ /* 开始按毫秒时间更新拨码与按键消抖状态的函数体。 */
    uint32_t now = HAL_GetTick(); /* 保存/定义当前上电毫秒数；初值来自 当前毫秒数()。 */
    uint8_t current = read_switches(); /* 保存/定义本次采样值或已有输出值；初值来自 read_switches()。 */

    if (current != candidate_switches) /* 判断：当前值  不等于  等待消抖确认的新拨码值；条件成立才执行对应语句或下一代码块。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        candidate_switches = current; /* 更新等待消抖确认的新拨码值；右侧计算为 当前值。 */
        switch_changed_tick = now; /* 更新原始拨码最近变化的时间；右侧计算为 当前时间/计数快照。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    if (current != stable_switches && /* 判断：当前值  不等于  消抖后已经认可的拨码值  并且；&& 要求相关条件同时成立。 */
        /*
         * 继续组合条件：当前时间/计数快照 - 原始拨码最近变化的时间  大于或等于  拨码新电平必须保持的确认时
         * 间)；与前面的条件一起决定是否进入分支。
         */
        now - switch_changed_tick >= DIP_SWITCH_DEBOUNCE_MS)
    { /* 开始此分支/循环/数据定义的代码块。 */
        stable_switches = current; /* 更新消抖后已经认可的拨码值；右侧计算为 当前值。 */
        set_buzzer(0U); /* 根据开关参数设置蜂鸣器有效电平。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    update_buttons(now); /* 按消抖时间确认按键变化并处理标定按键。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

uint8_t Other_Get_Switches(void) /* 读取消抖后的四位拨码位掩码；下面是函数实现。 */
{ /* 开始读取消抖后的四位拨码位掩码的函数体。 */
    return stable_switches; /* 向调用者返回消抖后已经认可的拨码值。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

uint8_t Other_Get_Buttons(void) /* 读取消抖后的三个按键位掩码；下面是函数实现。 */
{ /* 开始读取消抖后的三个按键位掩码的函数体。 */
    return stable_buttons; /* 向调用者返回消抖后已经认可的按键值。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

uint8_t Other_Get_Team(uint8_t *team_red) /* 从队伍按键判断红/蓝；有效选择时写出 team_red 并返回 1；下面是函数实现。 */
{ /* 开始从队伍按键判断红/蓝；有效选择时写出 team_red 并返回 1的函数体。 */
    uint8_t buttons = Other_Get_Buttons() & /* 保存/定义消抖后的按键位掩码；初值来自 Other_Get_Buttons() &。 */
                      (BUTTON_TEAM_BLUE_MASK | BUTTON_TEAM_RED_MASK); /* 继续上一行的参数或运算：输入状态位掩码，用按位与判断对应按键/拨码是否有效。 */

    if (buttons != BUTTON_TEAM_BLUE_MASK && /* 判断：消抖后的按键位掩码  不等于  BUTTON_TEAM_BLUE_MASK  并且；&& 要求相关条件同时成立。 */
        /*
         * 继续组合条件：消抖后的按键位掩码  不等于  BUTTON_TEAM_RED_MASK) return 0U；
         * 与前面的条件一起决定是否进入分支。
         */
        buttons != BUTTON_TEAM_RED_MASK) return 0U;
    /*
     * 更新用于写出队伍的指针，1 为红队、0 为蓝队；右侧计算为 (消抖后的按键位掩码  等于
     * BUTTON_TEAM_RED_MASK)。
     */
    *team_red = (uint8_t)(buttons == BUTTON_TEAM_RED_MASK);
    return 1U; /* 返回 1，表示此检查成立/动作完成/已取得数据；由调用者进入对应后续流程。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

