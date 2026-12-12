/*
 * 模块简介：驱动层：编码器测量
 * 职责：读取 TIM3 左轮和 TIM4 右轮计数，计算本周期增量并累计有符号里程计数。
 * 输入与输出：输入为编码器 A/B 相；speed 单位是计数/10 ms，count 是累计计数，都不是毫米或 RPM。
 * 调用时机与链路：Application 初始化后启动编码器；TIM6 每 10 ms 先调用 Encoder_Update，再执行轮速控制。
 * 阅读要点：用 16 位模减法处理硬件计数回绕；极性修正后，两轮带动车体前进时计数应同为正向。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "Encoder.h" /* 引入驱动层：编码器测量的声明和类型；包含头文件本身不会执行函数。 */
#include "tim.h" /* 引入外设配置：定时器资源的声明和类型；包含头文件本身不会执行函数。 */
#include "Driver Configuration.h" /* 引入驱动层参数：硬件接线的声明和类型；包含头文件本身不会执行函数。 */

static volatile encoder_data_t encoder_left; /* 保存/定义左轮速度、累计计数及上次硬件计数。 */
static volatile encoder_data_t encoder_right; /* 保存/定义右轮速度、累计计数及上次硬件计数。 */

void Encoder_Init(void) /* 清零两轮软件/硬件计数并启动 TIM3、TIM4 编码器模式；下面是函数实现。 */
{ /* 开始清零两轮软件/硬件计数并启动 TIM3、TIM4 编码器模式的函数体。 */
    __HAL_TIM_SET_COUNTER(&htim3, 0); /* 把左轮 TIM3 硬件计数器清零，建立初始采样基准。 */
    __HAL_TIM_SET_COUNTER(&htim4, 0); /* 把右轮 TIM4 硬件计数器清零。 */
    encoder_left.count = encoder_right.count = 0; /* 更新数量或计数值，具体单位由本函数用途决定；右侧计算为 数量或计数值 = 0。 */
    encoder_left.last_count = encoder_right.last_count = 0; /* 更新上次读取的 16 位硬件计数器值；右侧计算为 上次读取的 16 位硬件计数器值 = 0。 */
    encoder_left.speed = encoder_right.speed = 0; /* 更新轮速目标或反馈，运动模块单位为计数/10 ms；右侧计算为 轮速目标或反馈 = 0。 */

    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK || /* 启动编码器接口，对 A/B 相变化进行硬件计数；根据 HAL 返回值判断是否成功并决定后续分支。 */
        HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK) /* 启动编码器接口，对 A/B 相变化进行硬件计数。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void encoder_sample(volatile encoder_data_t *encoder, /* 读取一次计数器，计算回绕修正后的增量并累计；下面是函数实现。 */
                           TIM_HandleTypeDef *timer, int16_t polarity) /* 声明/传入本次操作的定时器句柄地址；正负方向修正系数，取 +1 或 -1。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(timer); /* 读取当前 16 位计数器快照，范围 0～65535。 */
    /* 先做 16 位模减法，再按有符号增量解释；单周期位移须小于 32768。 */
    int16_t delta = (int16_t)(uint16_t)(now - encoder->last_count); /* 先按 16 位模减法求差，再解释为有符号数；例如 65530 到 4 得到 +10。 */

    encoder->last_count = now; /* 记下本次硬件计数，下次采样用它求新增量。 */
    encoder->speed = (int16_t)(delta * polarity); /* 按安装方向修正增量；此值表示过去 10 ms 的计数，不是 RPM。 */
    encoder->count += encoder->speed; /* 把本周期有符号增量累计为总里程计数，倒车时可以减少。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Encoder_Update(void) /* 采样左右编码器；应在 TIM6 的轮速控制之前调用；下面是函数实现。 */
{ /* 开始采样左右编码器；应在 TIM6 的轮速控制之前调用的函数体。 */
    /* 实际接线：左轮 PC6/PC7 = TIM3，右轮 PD12/PD13 = TIM4。 */
    encoder_sample(&encoder_left, &htim3, ENCODER_LEFT_POLARITY); /* 先采样左轮：PC6/PC7 输入到 TIM3，再按左轮编码器极性修正。 */
    encoder_sample(&encoder_right, &htim4, ENCODER_RIGHT_POLARITY); /* 再采样右轮：PD12/PD13 输入到 TIM4，使用右轮独立极性。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

int16_t Encoder_Get_Left_Speed(void) /* 读取左轮最近一个 10 ms 的编码器增量；下面是函数实现。 */
{ /* 开始读取左轮最近一个 10 ms 的编码器增量的函数体。 */
    return encoder_left.speed; /* 向调用者返回左轮速度、累计计数及上次硬件计数；轮速目标或反馈，运动模块单位为计数/10 ms。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

int16_t Encoder_Get_Right_Speed(void) /* 读取右轮最近一个 10 ms 的编码器增量；下面是函数实现。 */
{ /* 开始读取右轮最近一个 10 ms 的编码器增量的函数体。 */
    return encoder_right.speed; /* 向调用者返回右轮速度、累计计数及上次硬件计数；轮速目标或反馈，运动模块单位为计数/10 ms。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

int32_t Encoder_Get_Left_Count(void) /* 读取左轮累计有符号计数；下面是函数实现。 */
{ /* 开始读取左轮累计有符号计数的函数体。 */
    return encoder_left.count; /* 向调用者返回左轮速度、累计计数及上次硬件计数；数量或计数值，具体单位由本函数用途决定。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

int32_t Encoder_Get_Right_Count(void) /* 读取右轮累计有符号计数；下面是函数实现。 */
{ /* 开始读取右轮累计有符号计数的函数体。 */
    return encoder_right.count; /* 向调用者返回右轮速度、累计计数及上次硬件计数；数量或计数值，具体单位由本函数用途决定。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
