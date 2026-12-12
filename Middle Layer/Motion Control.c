/*
 * 模块简介：中间层：左右轮速度控制
 * 职责：维护停车、直接 PWM 和速度 PID 三种模式，统一向 Motor 输出左右轮控制量。
 * 输入与输出：Set_Speed 输入计数/10 ms，Set_PWM 输入有符号百分比；motion 保存目标、实际速度及最终 PWM。
 * 调用时机与链路：主循环设目标；TIM6 先采样编码器，再调用 Update 执行 PI/PID、前馈、限幅和 PWM 缓变。
 * 阅读要点：速度闭环缓变当前每 10 ms 最多变化 2 个百分点；直接 PWM 与停车接口不经过该缓变。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "Motion Control.h" /* 引入中间层：左右轮速度控制的声明和类型；包含头文件本身不会执行函数。 */
#include "Board.h" /* 引入驱动层：板级资源初始化的声明和类型；包含头文件本身不会执行函数。 */
#include "Control Configuration.h" /* 引入中间层参数：反馈控制的声明和类型；包含头文件本身不会执行函数。 */
#include "Encoder.h" /* 引入驱动层：编码器测量的声明和类型；包含头文件本身不会执行函数。 */
#include "Motor.h" /* 引入驱动层：左右电机输出的声明和类型；包含头文件本身不会执行函数。 */
#include "PID.h" /* 引入中间层：通用离散 PID的声明和类型；包含头文件本身不会执行函数。 */

static pid_t wheel_pid[2]; /* 保存/定义左右轮各自独立的 PID 状态。 */
static volatile motion_state_t motion; /* 保存/定义运动状态快照/共享状态，保存模式、目标、实测速率与 PWM。 */
static uint8_t start_boost_active[2]; /* 每轮独立记录是否正在使用启动/堵转助力。 */
static uint8_t start_boost_release_ticks[2]; /* 每轮连续达到释放速度的 10 ms 周期数。 */

static float clamp(float value, float limit) /* 限制目标轮速或 PWM 的绝对值；下面是函数实现。 */
{ /* 开始限制目标轮速或 PWM 的绝对值的函数体。 */
    if (value > limit) return limit; /* 判断：输入值  大于  本次限幅的绝对值上界；成立时：向调用者返回本次限幅的绝对值上界。 */
    if (value < -limit) return -limit; /* 判断：输入值  小于  -本次限幅的绝对值上界；成立时：向调用者返回本次限幅的绝对值上界。 */
    return value; /* 向调用者返回当前输入值或待处理字节。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static float abs_float(float value)
{
    return value < 0.0f ? -value : value;
}

static void reset_start_boost(wheel_id_t wheel)
{
    start_boost_active[wheel] = 0U;
    start_boost_release_ticks[wheel] = 0U;
    if (wheel == WHEEL_LEFT) motion.left_boost = 0U;
    else motion.right_boost = 0U;
}

static int16_t ramp_pwm(int16_t current, int16_t target) /* 限制一个周期内 PWM 的变化幅度，形成缓启动/缓减速；下面是函数实现。 */
{ /* 开始限制一个周期内 PWM 的变化幅度，形成缓启动/缓减速的函数体。 */
    if (target > current + WHEEL_PWM_RAMP_STEP_PERCENT) /* 目标 PWM 比当前值高出一个允许步长以上，本周期只能增加一个步长。 */
        return (int16_t)(current + WHEEL_PWM_RAMP_STEP_PERCENT); /* 缓慢增大 PWM；当前配置下每 10 ms 增加最多 2 个百分点。 */
    if (target < current - WHEEL_PWM_RAMP_STEP_PERCENT) /* 目标 PWM 比当前值低出一个允许步长以上，本周期只减小一个步长。 */
        return (int16_t)(current - WHEEL_PWM_RAMP_STEP_PERCENT); /* 缓慢减小 PWM；普通闭环减速也经过这个限制。 */
    return target; /* 已经相差不超过一个步长，直接使用目标 PWM。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void apply_pwm(int16_t left_percent, int16_t right_percent) /* 调用电机驱动并保存最终左右 PWM 指令供日志读取；下面是函数实现。 */
{ /* 开始调用电机驱动并保存最终左右 PWM 指令供日志读取的函数体。 */
    Motor_Set_PWM(left_percent, right_percent); /* 把最终左右 PWM 交给底层驱动，真正更新方向 GPIO 和 TIM1 比较值。 */
    motion.left_pwm = left_percent; /* 记录左轮最终输出指令，供下一次缓变和调试日志使用。 */
    motion.right_pwm = right_percent; /* 记录右轮最终输出指令；这不是驱动板电流或转速实测值。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Motion_Control_Init(void) /* 初始化左右轮 PID，清零运动输出，再启动电机 PWM；下面是函数实现。 */
{ /* 开始初始化左右轮 PID，清零运动输出，再启动电机 PWM的函数体。 */
    /* 固定前馈会占用一部分 PWM，PID 只使用剩余空间，抗饱和判断才与最终输出一致。 */
    float limit = WHEEL_PID_PWM_LIMIT - WHEEL_PID_FEEDFORWARD_PERCENT;
    if (limit < 0.0f) limit = 0.0f;
    PID_Init(&wheel_pid[WHEEL_LEFT], WHEEL_LEFT_KP, WHEEL_LEFT_KI, WHEEL_LEFT_KD, /* 设置控制器增益与限幅，然后清空历史误差和积分。 */
             limit, WHEEL_PID_I_LIMIT); /* 继续上一行的参数或运算：本次限幅的绝对值上界；轮速积分项对输出的最大贡献，PWM 百分点。 */
    PID_Init(&wheel_pid[WHEEL_RIGHT], WHEEL_RIGHT_KP, WHEEL_RIGHT_KI, WHEEL_RIGHT_KD, /* 设置控制器增益与限幅，然后清空历史误差和积分。 */
             limit, WHEEL_PID_I_LIMIT); /* 继续上一行的参数或运算：本次限幅的绝对值上界；轮速积分项对输出的最大贡献，PWM 百分点。 */
    Motion_Control_Stop(); /* 立即清零左右 PWM 和目标，退出速度闭环。 */
    Motor_Init(); /* 启动 TIM1 左右电机 PWM 通道。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Motion_Control_Set_PWM(int16_t left_percent, int16_t right_percent) /* 切换到开环/停车模式，清 PID 和速度目标后立即输出 PWM；下面是函数实现。 */
{ /* 开始切换到开环/停车模式，清 PID 和速度目标后立即输出 PWM的函数体。 */
    uint32_t primask = Board_Enter_Critical(); /* 保存/定义进入临界区之前的中断屏蔽状态；初值来自 Board_Enter_Critical()。 */
    PID_Reset(&wheel_pid[WHEEL_LEFT]); /* 清空控制器历史状态；不改 kp、ki、kd 和限幅参数。 */
    PID_Reset(&wheel_pid[WHEEL_RIGHT]); /* 清空控制器历史状态；不改 kp、ki、kd 和限幅参数。 */
    reset_start_boost(WHEEL_LEFT);
    reset_start_boost(WHEEL_RIGHT);
    motion.left_target = motion.right_target = 0.0f; /* 直接 PWM 模式不使用速度目标，将左右目标一并清零。 */
    motion.mode = (left_percent || right_percent) ? MOTION_OPEN_LOOP : MOTION_STOP; /* 任意一轮 PWM 非零就选择开环模式；两轮都为零则选择停车模式。 */
    apply_pwm((int16_t)clamp(left_percent, 100.0f), (int16_t)clamp(right_percent, 100.0f)); /* 调用电机驱动并保存最终左右 PWM 指令供日志读取。 */
    Board_Exit_Critical(primask); /* 恢复进入临界区之前的中断状态。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Motion_Control_Set_Speed(float left_counts, float right_counts) /* 保存轮速目标；停车、反向或切模式时清除对应 PID 历史和旧输出；下面是函数实现。 */
{ /* 开始保存轮速目标；停车、反向或切模式时清除对应 PID 历史和旧输出的函数体。 */
    uint8_t reset_left, reset_right; /* 保存/定义左轮是否因切模式、停车或反向而需要清除 PID；右轮是否因切模式、停车或反向而需要清除 PID。 */
    uint32_t primask = Board_Enter_Critical(); /* 保存/定义进入临界区之前的中断屏蔽状态；初值来自 Board_Enter_Critical()。 */
    left_counts = clamp(left_counts, WHEEL_SPEED_LIMIT_COUNTS); /* 限制左轮目标速度的正负幅值，单位计数/10 ms。 */
    right_counts = clamp(right_counts, WHEEL_SPEED_LIMIT_COUNTS); /* 同样限制右轮目标速度，避免外环给出超过配置的目标。 */
    /* 模式切换、停车或反向时清除积分；同向调整速度保留积分。 */
    /* 左轮切入闭环、目标为零，或下一行判断的目标反向时，需要清除旧控制状态。 */
    reset_left = (uint8_t)(motion.mode != MOTION_SPEED_PID || left_counts == 0.0f ||
                          left_counts * motion.left_target < 0.0f); /* 新旧目标乘积小于零说明左右符号相反，即左轮目标发生反向。 */
    reset_right = (uint8_t)(motion.mode != MOTION_SPEED_PID || right_counts == 0.0f || /* 右轮切入闭环、目标为零或反向时，同样需要重置。 */
                           right_counts * motion.right_target < 0.0f); /* 用新旧右轮目标的乘积判断是否反向。 */
    if (reset_left)
    {
        PID_Reset(&wheel_pid[WHEEL_LEFT]); /* 只有需要重置时才清左轮 PID；同向连续设速保留积分。 */
        reset_start_boost(WHEEL_LEFT);
    }
    if (reset_right)
    {
        PID_Reset(&wheel_pid[WHEEL_RIGHT]); /* 只清需要重置的右轮 PID，避免每次设速都丢失积分。 */
        reset_start_boost(WHEEL_RIGHT);
    }
    motion.left_target = left_counts; /* 保存左轮目标，TIM6 下一次中断会读取它并计算 PWM。 */
    motion.right_target = right_counts; /* 保存右轮目标；这里设的是速度目标，不是直接驱动电机。 */
    motion.mode = (left_counts != 0.0f || right_counts != 0.0f) ? MOTION_SPEED_PID : MOTION_STOP; /* 有任意非零速度目标就进入速度闭环；两轮目标都为零就停车。 */
    /* 停车、反向或切换模式时撤销旧输出；连续同向设速不打断 PWM。 */
    if (reset_left || reset_right) /* 只要一侧切模式、反向或停车，就撤销该侧旧 PWM。 */
        /* 需要重置的一侧先置零；另一侧保留已有 PWM，避免同向连续设速打断输出。 */
        apply_pwm(reset_left ? 0 : motion.left_pwm, reset_right ? 0 : motion.right_pwm);
    Board_Exit_Critical(primask); /* 恢复进入临界区之前的中断状态。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Motion_Control_Set_RPM(float left_rpm, float right_rpm) /* 把左右轮 RPM 目标换算为各自编码器计数目标，再交给速度 PID。 */
{
    float left_counts = left_rpm * WHEEL_LEFT_COUNTS_PER_REV / WHEEL_RPM_TIMEBASE; /* 左轮 RPM 转为计数/10 ms。 */
    float right_counts = right_rpm * WHEEL_RIGHT_COUNTS_PER_REV / WHEEL_RPM_TIMEBASE; /* 右轮 RPM 转为计数/10 ms。 */

    Motion_Control_Set_Speed(left_counts, right_counts); /* 统一复用原有速度闭环入口。 */
}

void Motion_Control_Set_PID(wheel_id_t wheel, const wheel_pid_gains_t *gains) /* 在临界区修改一侧轮速 PID 增益并清历史状态；下面是函数实现。 */
{ /* 开始在临界区修改一侧轮速 PID 增益并清历史状态的函数体。 */
    uint32_t primask; /* 保存/定义进入临界区之前的中断屏蔽状态。 */
    pid_t *pid; /* 保存/定义当前要更新的 PID 控制器状态指针。 */
    /*
     * 判断：待设置或查询的左右轮编号  大于  “右轮编号”；成立时：结束本次函数调用，返回上一层；
     * 不会停止其他模块的主循环更新。
     */
    if ((unsigned int)wheel > WHEEL_RIGHT) return;
    primask = Board_Enter_Critical(); /* 更新进入临界区之前的中断屏蔽状态；数据来源：保存原中断屏蔽状态并关中断，开始短临界区。 */
    pid = &wheel_pid[wheel]; /* 更新当前要更新的 PID 控制器状态指针；右侧计算为 &左右轮各自独立的 PID 状态[待设置或查询的左右轮编号]。 */
    pid->kp = gains->kp; /* 更新比例增益，决定当前误差的修正力度；右侧计算为 比例增益。 */
    pid->ki = gains->ki; /* 更新每次调用的积分增益，固定控制周期下使用；右侧计算为 每次调用的积分增益。 */
    pid->kd = gains->kd; /* 更新对反馈变化量的微分增益；右侧计算为 对反馈变化量的微分增益。 */
    PID_Reset(pid); /* 清空控制器历史状态；不改 kp、ki、kd 和限幅参数。 */
    Board_Exit_Critical(primask); /* 恢复进入临界区之前的中断状态。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Motion_Control_Get_PID(wheel_id_t wheel, wheel_pid_gains_t *gains) /* 在临界区复制一侧轮速 PID 参数；下面是函数实现。 */
{ /* 开始在临界区复制一侧轮速 PID 参数的函数体。 */
    uint32_t primask; /* 保存/定义进入临界区之前的中断屏蔽状态。 */
    /*
     * 判断：待设置或查询的左右轮编号  大于  “右轮编号”；成立时：结束本次函数调用，返回上一层；
     * 不会停止其他模块的主循环更新。
     */
    if ((unsigned int)wheel > WHEEL_RIGHT) return;
    primask = Board_Enter_Critical(); /* 更新进入临界区之前的中断屏蔽状态；数据来源：保存原中断屏蔽状态并关中断，开始短临界区。 */
    gains->kp = wheel_pid[wheel].kp; /* 更新比例增益，决定当前误差的修正力度；右侧计算为 左右轮各自独立的 PID 状态[待设置或查询的左右轮编号].比例增益。 */
    /*
     * 更新每次调用的积分增益，固定控制周期下使用；右侧计算为 左右轮各自独立的 PID 状态[待设置或查询的左右
     * 轮编号].每次调用的积分增益。
     */
    gains->ki = wheel_pid[wheel].ki;
    gains->kd = wheel_pid[wheel].kd; /* 更新对反馈变化量的微分增益；右侧计算为 左右轮各自独立的 PID 状态[待设置或查询的左右轮编号].对反馈变化量的微分增益。 */
    Board_Exit_Critical(primask); /* 恢复进入临界区之前的中断状态。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Motion_Control_Get_State(motion_state_t *state) /* 在临界区复制一致的运动目标、实际速度和 PWM 快照；下面是函数实现。 */
{ /* 开始在临界区复制一致的运动目标、实际速度和 PWM 快照的函数体。 */
    uint32_t primask = Board_Enter_Critical(); /* 保存/定义进入临界区之前的中断屏蔽状态；初值来自 Board_Enter_Critical()。 */
    *state = motion; /* 更新状态值或调用者提供的状态快照地址；右侧计算为 运动状态快照/共享状态。 */
    Board_Exit_Critical(primask); /* 恢复进入临界区之前的中断状态。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Motion_Control_Stop(void) /* 立即清零左右 PWM 和目标，退出速度闭环；下面是函数实现。 */
{ /* 开始立即清零左右 PWM 和目标，退出速度闭环的函数体。 */
    Motion_Control_Set_PWM(0, 0); /* 通过统一开环接口立即清零两轮输出，并清 PID 与速度目标；停车不缓慢爬坡。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static int16_t wheel_update(wheel_id_t wheel, pid_t *pid, float target, int16_t speed) /* 计算单轮 PID 与启动助力，返回整数 PWM。 */
{ /* 开始计算单轮 PID 修正、方向前馈和限幅，返回整数 PWM的函数体。 */
    float output; /* 保存/定义算法输出值或用于写出结果的指针。 */
    float target_abs;
    float directed_speed;
    if (target == 0.0f) /* 该轮速度目标为零时直接进入清控制器和零输出分支。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        PID_Reset(pid); /* 清空控制器历史状态；不改 kp、ki、kd 和限幅参数。 */
        reset_start_boost(wheel);
        return 0; /* 零目标释放电机，不做位置保持。 */ /* 该轮目标为零，返回零 PWM；不执行位置保持。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    target_abs = abs_float(target);
    directed_speed = target > 0.0f ? (float)speed : -(float)speed;
    if (target > 0.0f || target_abs < WHEEL_START_BOOST_MIN_TARGET_COUNTS)
    {
        /* 55%固定助力只用于后退堵转恢复；前进始终由正常速度PID连续控制。 */
        reset_start_boost(wheel);
    }
    else if (start_boost_active[wheel] != 0U)
    {
        if (directed_speed >= WHEEL_START_BOOST_RELEASE_SPEED_COUNTS)
        {
            if (start_boost_release_ticks[wheel] < WHEEL_START_BOOST_RELEASE_TICKS)
                start_boost_release_ticks[wheel]++;
            if (start_boost_release_ticks[wheel] >= WHEEL_START_BOOST_RELEASE_TICKS)
            {
                reset_start_boost(wheel);
                PID_Reset(pid); /* 恢复闭环前清除堵转前的积分和历史反馈，避免突然冲击。 */
            }
        }
        else
        {
            start_boost_release_ticks[wheel] = 0U;
        }
    }
    else if (directed_speed < WHEEL_START_BOOST_ENTER_SPEED_COUNTS)
    {
        /* 低速或堵转后立即使用实测可恢复的固定 PWM，避免 PID 先冲到过高占空比。 */
        start_boost_active[wheel] = 1U;
        start_boost_release_ticks[wheel] = 0U;
        PID_Reset(pid); /* 助力期间不再计算 PID，因此这里清除旧积分。 */
    }

    if (start_boost_active[wheel] != 0U)
    {
        if (wheel == WHEEL_LEFT) motion.left_boost = 1U;
        else motion.right_boost = 1U;
        output = target > 0.0f ? WHEEL_START_BOOST_PWM_PERCENT :
                                 -WHEEL_START_BOOST_PWM_PERCENT;
        return (int16_t)(output >= 0.0f ? output + 0.5f : output - 0.5f);
    }

    if (wheel == WHEEL_LEFT) motion.left_boost = 0U;
    else motion.right_boost = 0U;
    output = PID_Calc(pid, target, speed); /* 轮子已经转动后才恢复正常速度闭环。 */
    output += target > 0.0f ? WHEEL_PID_FEEDFORWARD_PERCENT : /* 正向目标加正前馈，负向目标加下一行的负前馈。 */
                              -WHEEL_PID_FEEDFORWARD_PERCENT; /* 反向目标使用负前馈，当前幅值为 35 个 PWM 百分点。 */
    output = clamp(output, WHEEL_PID_PWM_LIMIT); /* 前馈叠加后再限制 PWM 总输出。 */
    return (int16_t)(output >= 0.0f ? output + 0.5f : output - 0.5f); /* 按正负方向加减 0.5 后转整数，实现四舍五入，返回整数 PWM 百分比。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Motion_Control_Update(void) /* TIM6 中读取实际轮速，执行闭环并通过缓变更新 PWM；下面是函数实现。 */
{ /* 开始TIM6 中读取实际轮速，执行闭环并通过缓变更新 PWM的函数体。 */
    int16_t left, right; /* 保存/定义左轮的输出、计数或参数，具体单位由当前函数定义；右轮的输出、计数或参数，具体单位由当前函数定义。 */
    motion.left_speed = Encoder_Get_Left_Speed(); /* 读取 TIM6 刚刚采样的左轮实际计数增量。 */
    motion.right_speed = Encoder_Get_Right_Speed(); /* 读取同一控制周期的右轮实际计数增量。 */
    if (motion.mode != MOTION_SPEED_PID) return; /* 停车或开环时只更新反馈记录，不让 PID 覆盖当前开环指令。 */
    left = wheel_update(WHEEL_LEFT, &wheel_pid[WHEEL_LEFT], motion.left_target, motion.left_speed); /* 按左轮目标和反馈计算左轮期望 PWM。 */
    right = wheel_update(WHEEL_RIGHT, &wheel_pid[WHEEL_RIGHT], motion.right_target, motion.right_speed); /* 按右轮独立 PID 参数计算右轮期望 PWM。 */
    apply_pwm(start_boost_active[WHEEL_LEFT] != 0U ? left : ramp_pwm(motion.left_pwm, left),
              start_boost_active[WHEEL_RIGHT] != 0U ? right : ramp_pwm(motion.right_pwm, right));
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

