/*
 * 模块简介：驱动层：三路舵机脉宽
 * 职责：用 TIM2 的 CH1/CH2/CH3 分别控制抓取抬升、夹爪开合和摄像头俯仰。
 * 输入与输出：输入 pulse_us 是微秒，不是角度；输出比较值并记录指令，Get_Pulse 读回的是设定值而非舵机位置。
 * 调用时机与链路：初始化输出各自中位；任务进入相关状态时设定脉宽，20 ms 周期波形由硬件持续产生。
 * 阅读要点：当前上电抬升/夹爪/相机为 1560/1260/1500 us；搜索与近看相机位置为 1970/1790 us，
 * 实际值以配置为准。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "PWM Servo.h" /* 引入驱动层：三路舵机脉宽的声明和类型；包含头文件本身不会执行函数。 */
#include "tim.h" /* 引入外设配置：定时器资源的声明和类型；包含头文件本身不会执行函数。 */
#include "Driver Configuration.h" /* 引入驱动层参数：硬件接线的声明和类型；包含头文件本身不会执行函数。 */

typedef struct /* 定义结构体类型，把相关状态字段组织在一起供模块传递和保存。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    TIM_HandleTypeDef *timer; /* 保存/定义本次操作的定时器句柄地址。 */
    uint32_t channel; /* 保存/定义定时器输出通道。 */
    uint16_t min_us; /* 保存/定义舵机允许的最小脉宽，微秒。 */
    uint16_t middle_us; /* 保存/定义舵机配置的中位脉宽，微秒。 */
    uint16_t max_us; /* 保存/定义舵机允许的最大脉宽，微秒。 */
    uint16_t pulse_us; /* 保存/定义舵机指令脉宽，微秒；不是实际位置反馈。 */
} servo_channel_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

static servo_channel_t servos[SERVO_COUNT] = /* 保存/定义三路舵机的定时器通道、范围和最近指令表；初值由下面的初始化表提供。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    {&htim2, TIM_CHANNEL_1, SERVO_GRIPPER_LIFT_MIN_US, /* 静态通道表的一条配置：依次记录对应硬件句柄/端口、通道/引脚及需要的参数。 */
     /*
      * 继续上一行的参数或运算：对应舵机的上电中位允许/目标脉宽，单位微秒；对应舵机的最大允许/目标脉宽，
      * 单位微秒。
      */
     SERVO_GRIPPER_LIFT_MID_US, SERVO_GRIPPER_LIFT_MAX_US, 0},
    {&htim2, TIM_CHANNEL_2, SERVO_GRIPPER_CLAW_MIN_US, /* 静态通道表的一条配置：依次记录对应硬件句柄/端口、通道/引脚及需要的参数。 */
     /*
      * 继续上一行的参数或运算：对应舵机的上电中位允许/目标脉宽，单位微秒；对应舵机的最大允许/目标脉宽，
      * 单位微秒。
      */
     SERVO_GRIPPER_CLAW_MID_US, SERVO_GRIPPER_CLAW_MAX_US, 0},
    {&htim2, TIM_CHANNEL_3, SERVO_CAMERA_LIFT_MIN_US, /* 静态通道表的一条配置：依次记录对应硬件句柄/端口、通道/引脚及需要的参数。 */
     /*
      * 继续上一行的参数或运算：对应舵机的上电中位允许/目标脉宽，单位微秒；对应舵机的最大允许/目标脉宽，
      * 单位微秒。
      */
     SERVO_CAMERA_LIFT_MID_US, SERVO_CAMERA_LIFT_MAX_US, 0}
}; /* 结束当前结构体、枚举或静态数组定义。 */

void PWM_Servo_Init(void) /* 启动三路舵机并输出各自配置的中位脉宽；下面是函数实现。 */
{ /* 开始启动三路舵机并输出各自配置的中位脉宽的函数体。 */
    uint8_t i; /* 保存/定义逐项处理数组/字节的循环下标。 */
    PWM_Servo_Disable_All(); /* 初始化先关闭三路舵机输出，下一步再分别写入各自中位并启动。 */
    /* 上电分别输出各通道的 MID_US：当前抬升 1560、夹爪 1260、摄像头 1500 微秒。 */
    for (i = 0; i < SERVO_COUNT; ++i) PWM_Servo_Set_Middle((servo_id_t)i); /* 依次设定抬升、夹爪、摄像头中位；当前分别为 1560、1260、1500 微秒。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void PWM_Servo_Set_Pulse(servo_id_t id, uint16_t pulse_us) /* 限制舵机脉宽并写入 TIM2 通道；必要时启动 PWM；下面是函数实现。 */
{ /* 开始限制舵机脉宽并写入 TIM2 通道；必要时启动 PWM的函数体。 */
    servo_channel_t *servo; /* 保存/定义当前操作的舵机通道配置指针。 */
    if ((unsigned int)id >= SERVO_COUNT) return; /* 编号不在三路舵机范围内则结束本次调用，不访问数组之外的内存。 */
    servo = &servos[id]; /* 按舵机编号取得该通道的定时器、通道号、允许范围及上次脉宽。 */

    if (pulse_us < servo->min_us) pulse_us = servo->min_us; /* 请求脉宽小于本通道下限时，限制为最小允许脉宽。 */
    if (pulse_us > servo->max_us) pulse_us = servo->max_us; /* 请求脉宽超过本通道上限时，限制为最大允许脉宽。 */

    /* TIM2 计数频率 1 MHz、周期 20 ms，因此 CCR 数值就是脉宽 us。 */
    __HAL_TIM_SET_COMPARE(servo->timer, servo->channel, pulse_us); /* TIM2 每个计数为 1 微秒，直接把请求微秒数写入该通道比较寄存器。 */
    if (servo->pulse_us == 0) /* 上次记录为 0 表示尚未启动/已关闭，首次设值时需要启动 PWM。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        if (HAL_TIM_PWM_Start(servo->timer, servo->channel) != HAL_OK) /* 启动指定 PWM 通道，由硬件持续产生波形；根据 HAL 返回值判断是否成功并决定后续分支。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    servo->pulse_us = pulse_us; /* 保存最终设置的脉宽；这是软件指令记录，没有读取舵机实际角度。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void PWM_Servo_Set_Middle(servo_id_t id) /* 把指定舵机设置到配置的中位脉宽；下面是函数实现。 */
{ /* 开始把指定舵机设置到配置的中位脉宽的函数体。 */
    if ((unsigned int)id >= SERVO_COUNT) return; /* 编号不在三路舵机范围内则结束本次调用，不访问数组之外的内存。 */
    PWM_Servo_Set_Pulse(id, servos[id].middle_us); /* 设置指定舵机的脉宽；舵机编号，按抬升、夹爪、摄像头排列；三路舵机的定时器通道、范围和最近指令表。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void PWM_Servo_Disable(servo_id_t id) /* 把指定舵机比较值清零并停止 PWM 通道；下面是函数实现。 */
{ /* 开始把指定舵机比较值清零并停止 PWM 通道的函数体。 */
    servo_channel_t *servo; /* 保存/定义当前操作的舵机通道配置指针。 */
    if ((unsigned int)id >= SERVO_COUNT) return; /* 编号不在三路舵机范围内则结束本次调用，不访问数组之外的内存。 */
    servo = &servos[id]; /* 按舵机编号取得该通道的定时器、通道号、允许范围及上次脉宽。 */
    __HAL_TIM_SET_COMPARE(servo->timer, servo->channel, 0); /* 写入指定 PWM 通道比较值；TIM2 的比较值单位为微秒。 */
    HAL_TIM_PWM_Stop(servo->timer, servo->channel); /* 关闭指定 PWM 输出通道。 */
    servo->pulse_us = 0; /* 记录该通道已关闭，下次设置脉宽会重新启动 PWM。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void PWM_Servo_Disable_All(void) /* 依次关闭全部舵机通道；下面是函数实现。 */
{ /* 开始依次关闭全部舵机通道的函数体。 */
    uint8_t i; /* 保存/定义逐项处理数组/字节的循环下标。 */
    /*
     * 按索引遍历指定范围，每轮执行一次后面的循环体；逐项处理数组/字节的循环下标；舵机数量，
     * 同时作为数组长度和编号上界。
     */
    for (i = 0; i < SERVO_COUNT; ++i) PWM_Servo_Disable((servo_id_t)i);
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

uint16_t PWM_Servo_Get_Pulse(servo_id_t id) /* 读回软件设置的舵机脉宽；0 表示已关闭；下面是函数实现。 */
{ /* 开始读回软件设置的舵机脉宽；0 表示已关闭的函数体。 */
    /*
     * 判断：舵机编号  大于或等于  “舵机数量，同时作为数组长度和编号上界”；成立时：返回 0，
     * 表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。
     */
    if ((unsigned int)id >= SERVO_COUNT) return 0;
    return servos[id].pulse_us; /* 返回指定舵机最近设定的脉宽，0 表示关闭，不代表角度为零。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
