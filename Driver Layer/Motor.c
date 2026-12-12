/*
 * 模块简介：驱动层：左右电机输出
 * 职责：把左右轮 -100～100 的逻辑 PWM 百分比转换为方向 GPIO 和 TIM1 比较寄存器。
 * 输入与输出：正数代表逻辑前进，负数代表逻辑后退；左右安装方向由 MOTOR_LEFT/RIGHT_POLARITY 修正。
 * 调用时机与链路：Motion Control 调用本模块；TIM1_CH4 控制左轮、CH3 控制右轮，PWM 由定时器硬件持续输出。
 * 阅读要点：本模块没有速度反馈；日志中的 PWM 是软件指令，不能单独证明电机已经转动。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "Motor.h" /* 引入驱动层：左右电机输出的声明和类型；包含头文件本身不会执行函数。 */

#include "Driver Configuration.h" /* 引入驱动层参数：硬件接线的声明和类型；包含头文件本身不会执行函数。 */
#include "tim.h" /* 引入外设配置：定时器资源的声明和类型；包含头文件本身不会执行函数。 */

static int16_t clamp_percent(int16_t percent) /* 把有符号 PWM 限制到 -100～100 百分比；下面是函数实现。 */
{ /* 开始把有符号 PWM 限制到 -100～100 百分比的函数体。 */
    if (percent > 100) return 100; /* 判断：有符号 PWM 百分比  大于  100；成立时：向调用者返回100。 */
    if (percent < -100) return -100; /* 判断：有符号 PWM 百分比  小于  -100；成立时：向调用者返回-100。 */
    return percent; /* 向调用者返回有符号 PWM 百分比。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void set_direction(GPIO_TypeDef *dir1_port, uint16_t dir1_pin, /* 根据有符号输出选择两个方向引脚；零输出将两脚置低；下面是函数实现。 */
                          GPIO_TypeDef *dir2_port, uint16_t dir2_pin, /* 声明/传入第二方向引脚所在 GPIO 端口；第二方向引脚位掩码。 */
                          int16_t percent) /* 声明/传入有符号 PWM 百分比。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    HAL_GPIO_WritePin(dir1_port, dir1_pin, /* 设置指定 GPIO 输出高/低电平。 */
                      percent > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET); /* 输出为正时第一方向脚置高，否则置低；?: 是根据正负选择电平。 */
    HAL_GPIO_WritePin(dir2_port, dir2_pin, /* 设置指定 GPIO 输出高/低电平。 */
                      percent < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET); /* 输出为负时第二方向脚置高，否则置低；零输出时两方向脚都低。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Motor_Init(void) /* 启动 TIM1 左右电机 PWM 通道；下面是函数实现。 */
{ /* 开始启动 TIM1 左右电机 PWM 通道的函数体。 */
    if (HAL_TIM_PWM_Start(&htim1, MOTOR_LEFT_PWM_CHANNEL) != HAL_OK || /* 启动指定 PWM 通道，由硬件持续产生波形；根据 HAL 返回值判断是否成功并决定后续分支。 */
        HAL_TIM_PWM_Start(&htim1, MOTOR_RIGHT_PWM_CHANNEL) != HAL_OK) /* 启动指定 PWM 通道，由硬件持续产生波形。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        Error_Handler(); /* 初始化失败时停在错误处理循环；不会自行恢复任务。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Motor_Set_PWM(int16_t left_percent, int16_t right_percent) /* 把左右逻辑 PWM 百分比经过极性修正后写入方向引脚与比较寄存器；下面是函数实现。 */
{ /* 开始把左右逻辑 PWM 百分比经过极性修正后写入方向引脚与比较寄存器的函数体。 */
    int16_t left = clamp_percent(left_percent) * MOTOR_LEFT_POLARITY; /* 把左轮 PWM 限制到正负 100%，再按左电机安装方向修正正负号。 */
    int16_t right = clamp_percent(right_percent) * MOTOR_RIGHT_POLARITY; /* 右轮独立限幅和方向修正，统一上层“正值前进”的约定。 */
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U; /* 取得每个 PWM 周期的计数总数；ARR=8399 时 period=8400。 */

    __HAL_TIM_SET_COMPARE(&htim1, MOTOR_LEFT_PWM_CHANNEL, 0U); /* 切换方向之前先撤销左轮 PWM，避免保留旧占空比同时改方向。 */
    __HAL_TIM_SET_COMPARE(&htim1, MOTOR_RIGHT_PWM_CHANNEL, 0U); /* 同样先撤销右轮 PWM，再设置方向 GPIO。 */
    set_direction(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN, /* 根据有符号输出选择两个方向引脚；零输出将两脚置低。 */
                  /*
                   * 继续上一行的参数或运算：该信号所在的 GPIO 端口地址，必须与实际接线一致；
                   * 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；左轮的输出、计数或参数，
                   * 具体单位由当前函数定义。
                   */
                  MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN, left);
    set_direction(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN, /* 根据有符号输出选择两个方向引脚；零输出将两脚置低。 */
                  /*
                   * 继续上一行的参数或运算：该信号所在的 GPIO 端口地址，必须与实际接线一致；
                   * 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；右轮的输出、计数或参数，
                   * 具体单位由当前函数定义。
                   */
                  MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN, right);
    __HAL_TIM_SET_COMPARE(&htim1, MOTOR_LEFT_PWM_CHANNEL, /* 准备写入 TIM1 电机 PWM 的比较值；下一行把百分比转换为定时器计数。 */
                          period * (uint32_t)(left < 0 ? -left : left) / 100U); /* 取左 PWM 绝对值换算比较计数；例如 8400×60/100=5040。 */
    __HAL_TIM_SET_COMPARE(&htim1, MOTOR_RIGHT_PWM_CHANNEL, /* 准备写入 TIM1 电机 PWM 的比较值；下一行把百分比转换为定时器计数。 */
                          period * (uint32_t)(right < 0 ? -right : right) / 100U); /* 右轮同样把百分比换成比较值，方向已经由 GPIO 单独决定。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
