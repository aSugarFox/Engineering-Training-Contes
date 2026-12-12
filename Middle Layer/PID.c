/*
 * 模块简介：中间层：通用离散 PID
 * 职责：根据目标与反馈的误差计算 P、I、D 三项，并限制积分和最终输出。
 * 输入与输出：输入 set/feedback 的单位由调用者约定；轮速环输出 PWM 修正，视觉环输出左右轮速度修正。
 * 调用时机与链路：轮速环在 TIM6 固定 10 ms 周期调用；视觉环由任务更新调用，各控制器使用独立 pid_t。
 * 阅读要点：I 累加 ki*error；D 对反馈变化计算以减少目标跳变冲击；未显式传入 dt，改变调用周期后需要重新调参。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "PID.h" /* 引入中间层：通用离散 PID的声明和类型；包含头文件本身不会执行函数。 */

static float limit_float(float value, float max) /* 把浮点值按正负对称范围限幅；下面是函数实现。 */
{ /* 开始把浮点值按正负对称范围限幅的函数体。 */
    if (value > max) /* 输入超过正上限，下一句返回正上限，防止输出继续增大。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        return max; /* 超过正上限时返回 max。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    if (value < -max) /* 输入低于负下限，下一句返回 -max，限制反向输出。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        return -max; /* 低于负下限时返回 -max，保留负方向。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    return value; /* 输入在允许范围内，直接返回原值。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* 设置控制器增益与限幅，然后清空历史误差和积分；下面是函数实现。 */
void PID_Init(pid_t *pid, float kp, float ki, float kd, float max_output, float max_integral)
{ /* 开始设置控制器增益与限幅，然后清空历史误差和积分的函数体。 */
    pid->kp = kp; /* 把传入的比例增益保存到该控制器。 */
    pid->ki = ki; /* 保存每个采样周期使用的积分增益。 */
    pid->kd = kd; /* 保存对反馈变化求微分使用的增益。 */
    pid->max_output = max_output; /* 保存输出绝对值上限，正向和反向都受此限制。 */
    pid->max_integral = max_integral; /* 保存积分项上限，防止误差长期积累后输出过大。 */
    PID_Reset(pid); /* 清空控制器历史状态；不改 kp、ki、kd 和限幅参数。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

float PID_Calc(pid_t *pid, float set, float feedback) /* 计算离散 PID；包含积分限幅、基本抗饱和和对反馈求微分；下面是函数实现。 */
{ /* 开始计算离散 PID；包含积分限幅、基本抗饱和和对反馈求微分的函数体。 */
    /* 对实际反馈变化求微分；首次没有历史反馈时 D 为 0，避免把目标跳变直接放大成微分冲击。 */
    float derivative = pid->has_feedback ? -pid->kd * (feedback - pid->feedback) : 0.0f;
    float candidate, trial; /* 保存/定义本次试算的积分项；试算输出，用于决定是否继续积分。 */
    pid->set = set; /* 保存这次计算的目标值。 */
    pid->feedback = feedback; /* 在微分项已经使用旧反馈之后，再保存本次实际反馈。 */
    pid->has_feedback = 1; /* 标记已有历史反馈；从下一次开始可以计算反馈变化量。 */
    pid->last_error = pid->error; /* 把旧误差留存，再在下一行计算本次误差。 */
    pid->error = pid->set - pid->feedback; /* 误差等于目标减实际；实际低于目标时误差为正。 */
    if (pid->ki == 0.0f) pid->integral = 0.0f; /* 积分增益关闭时把旧积分清零，避免已关闭的 I 项仍影响输出。 */
    candidate = limit_float(pid->integral + pid->ki * pid->error, pid->max_integral); /* 先累加 ki×误差得到候选积分，再限制到允许范围；没有额外乘 dt。 */
    trial = pid->kp * pid->error + candidate + derivative; /* 用候选积分试算 P+I+D，检查接受本次积分后是否进一步饱和。 */

    /* 若试算输出已经正向饱和且误差还要求继续增大，则不接受本次积分；下一行处理负向饱和。 */
    if (!((trial > pid->max_output && pid->error > 0.0f) || /* 若试算输出超过正上限且误差仍为正，就不要继续往正向积分；下一行检查负向情况。 */
          (trial < -pid->max_output && pid->error < 0.0f))) /* 负向超限且误差仍为负时也不接受新积分；外层 ! 让其余情况进入更新积分的代码块。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        pid->integral = candidate; /* 接受本次候选积分；反向误差可以在输出饱和时逐渐释放已有积分。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    pid->output = pid->kp * pid->error + pid->integral + derivative; /* 相加比例项、已经接受的积分项和反馈微分项，得到本次输出。 */
    pid->output = limit_float(pid->output, pid->max_output); /* 再次限制最终输出，保证返回值不超过控制器正负输出上限。 */

    return pid->output; /* 返回本次受限控制量；轮速环把它当作 PWM 修正量使用。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void PID_Reset(pid_t *pid) /* 清空控制器历史状态；不改 kp、ki、kd 和限幅参数；下面是函数实现。 */
{ /* 开始清空控制器历史状态；不改 kp、ki、kd 和限幅参数的函数体。 */
    pid->set = 0.0f; /* 清零控制器目标值，建立下一轮处理的初始状态。 */
    pid->feedback = 0.0f; /* 清零控制器实际反馈值，建立下一轮处理的初始状态。 */
    pid->error = 0.0f; /* 清零目标与实际之间的有符号误差，建立下一轮处理的初始状态。 */
    pid->last_error = 0.0f; /* 清零上次控制误差，建立下一轮处理的初始状态。 */
    pid->integral = 0.0f; /* 清零积分项对输出的贡献，已包含 ki，建立下一轮处理的初始状态。 */
    pid->output = 0.0f; /* 清零算法输出值或用于写出结果的指针，建立下一轮处理的初始状态。 */
    pid->has_feedback = 0; /* 清零是否已有上次反馈，可用于计算微分，建立下一轮处理的初始状态。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
