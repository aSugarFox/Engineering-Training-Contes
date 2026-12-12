/*
 * 模块简介：中间层：图像目标接近
 * 职责：根据目标像素与期望像素的差，计算前进量和转向量，再合成为左右轮目标速度。
 * 输入与输出：输入有效标记、目标 x/y、阈值和速度限制；
 * 返回 -1 表示无有效目标、0 表示未完成、1 表示满足到位条件。
 * 调用时机与链路：状态机粗接近和细接近状态调用；相机换视角后重置 PID 并重新接收坐标。
 * 阅读要点：左右轮=前进量减/加转向量；横向偏差大时只转向。stable_frames 当前按函数调用次数累计，
 * 不保证是新图像帧。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "Vision Control.h" /* 引入中间层：图像目标接近的声明和类型；包含头文件本身不会执行函数。 */

#include "Control Configuration.h" /* 引入中间层参数：反馈控制的声明和类型；包含头文件本身不会执行函数。 */
#include "Motion Control.h" /* 引入中间层：左右轮速度控制的声明和类型；包含头文件本身不会执行函数。 */
#include "PID.h" /* 引入中间层：通用离散 PID的声明和类型；包含头文件本身不会执行函数。 */

static pid_t turn_pid; /* 保存/定义视觉横向误差控制器。 */
static pid_t distance_pid; /* 保存/定义视觉纵向误差控制器。 */
static uint8_t stable_frames; /* 保存/定义连续稳定观测/调用次数，具体计数来源见更新函数。 */

static float absolute_float(float value) /* 取得浮点数绝对值，用于误差大小判断；下面是函数实现。 */
{ /* 开始取得浮点数绝对值，用于误差大小判断的函数体。 */
    return value < 0.0f ? -value : value; /* 按条件选择返回值；?: 左侧条件为真取冒号前的值，否则取冒号后的值。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Vision_Control_Init(void) /* 初始化视觉横向和纵向控制器以及到位计数；下面是函数实现。 */
{ /* 开始初始化视觉横向和纵向控制器以及到位计数的函数体。 */
    PID_Init(&turn_pid, VISION_TURN_KP, VISION_TURN_KI, /* 设置控制器增益与限幅，然后清空历史误差和积分。 */
             /*
              * 继续上一行的参数或运算：视觉横向反馈微分增益，注意视觉更新频率；视觉转向修正的绝对值上限，
              * RPM。
              */
             VISION_TURN_KD, VISION_TURN_OUTPUT_LIMIT_RPM, 0.0f);
    PID_Init(&distance_pid, VISION_DISTANCE_KP, VISION_DISTANCE_KI, /* 设置控制器增益与限幅，然后清空历史误差和积分。 */
             /* 继续上一行的参数或运算：视觉纵向反馈微分增益；纵向 PID 自身输出上限，后面还受阶段速度限制。 */
             VISION_DISTANCE_KD, VISION_DISTANCE_OUTPUT_LIMIT_RPM, 0.0f);
    stable_frames = 0U; /* 清除到位累计次数，重新要求连续满足到位条件。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Vision_Control_Reset_PID(void) /* 清除视觉控制器历史，防止切视角沿用旧误差；下面是函数实现。 */
{ /* 开始清除视觉控制器历史，防止切视角沿用旧误差的函数体。 */
    PID_Reset(&turn_pid); /* 清空控制器历史状态；不改 kp、ki、kd 和限幅参数。 */
    PID_Reset(&distance_pid); /* 清空控制器历史状态；不改 kp、ki、kd 和限幅参数。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Vision_Control_Reset_Stability(void) /* 清除接近到位的连续调用计数；下面是函数实现。 */
{ /* 开始清除接近到位的连续调用计数的函数体。 */
    stable_frames = 0U; /* 清除到位累计次数，重新要求连续满足到位条件。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

int8_t Vision_Control_Update(uint8_t target_valid, int32_t target_x_px, /* 把图像误差变成前进和转向速度，并返回接近结果；下面是函数实现。 */
                             int32_t target_y_px, float desired_x_px, /* 声明/传入视觉物块当前纵坐标，像素；当前相机视角期望的物块横坐标，像素。 */
                             float max_forward_speed, /* 声明/传入允许的最大前进目标，RPM。 */
                             float min_forward_speed, float stop_y_px, /* 声明/传入允许的最小非零前进目标，RPM；停止前进的图像纵坐标阈值，像素。 */
                             float x_tolerance_px, /* 声明/传入到位时允许的横向像素误差。 */
                             float forward_x_limit_px) /* 声明/传入允许同时前进的最大横向像素误差。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    float x_error; /* 保存/定义期望横坐标减实际横坐标的误差，像素。 */
    float turn; /* 保存/定义视觉产生的左右轮转向修正量。 */
    float drive_speed; /* 保存/定义视觉产生的前进速度目标，RPM。 */

    if (target_valid == 0U) /* 上层没有提供有效目标时，不使用旧像素继续计算新的运动指令。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        Motion_Control_Stop(); /* 立即清零左右 PWM 和目标，退出速度闭环。 */
        return -1; /* 返回 -1 表示当前没有可用目标，交给状态机决定等待或重新搜索。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    x_error = desired_x_px - (float)target_x_px; /* 横向误差为期望 x 减当前 x；物块在右侧时该误差通常为负。 */
    turn = PID_Calc(&turn_pid, desired_x_px, (float)target_x_px); /* 横向控制器把像素误差换成左右轮差速修正，单位RPM。 */
    drive_speed = PID_Calc(&distance_pid, stop_y_px, (float)target_y_px); /* 纵向控制器以停止 Y 减当前 Y 计算前进目标；这是像素闭环而非真实毫米测距。 */
    if (drive_speed < 0.0f) drive_speed = 0.0f; /* 物块已经越过目标纵坐标时不倒车追踪，先把前进量置零。 */
    if (drive_speed > max_forward_speed) drive_speed = max_forward_speed; /* 前进量不能超过当前粗/细接近阶段的速度上限。 */
    if (drive_speed > 0.0f && drive_speed < min_forward_speed) /* 仍需要前进但算出的速度过小时，使用配置的最低非零速度。 */
        drive_speed = min_forward_speed; /* 抬到最低可运行速度；此限制过大会使接近末段仍然较快。 */

    if ((float)target_y_px >= stop_y_px && /* 必须先满足图像纵坐标已达到停止阈值，再同时检查横向是否对准。 */
        absolute_float(x_error) <= x_tolerance_px) /* 横向误差绝对值也在到位容差内，才进入停车与到位累计分支。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        Motion_Control_Stop(); /* 立即清零左右 PWM 和目标，退出速度闭环。 */
        if (stable_frames < VISION_APPROACH_STABLE_FRAMES) ++stable_frames; /* 累计一次到位调用；这里没有检查新帧序号，同一条视觉坐标可被重复累计。 */
        return stable_frames >= VISION_APPROACH_STABLE_FRAMES ? 1 : 0; /* 达到要求次数返回 1 告诉状态机完成；否则返回 0 表示继续等待。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    stable_frames = 0U; /* 清除到位累计次数，重新要求连续满足到位条件。 */
    if ((float)target_y_px >= stop_y_px || /* 纵向已到停止线，或下一行判断横向偏差过大时，禁止继续前进。 */
        absolute_float(x_error) > forward_x_limit_px) /* 横向误差超过允许前进的界限，只保留原地转向纠偏。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        drive_speed = 0.0f; /* 将前进分量清零，左右轮只按转向分量反向运动。 */
        if (absolute_float(turn) < VISION_TURN_MIN_SPEED_RPM) /* 纯转向修正幅度过小时，抬到配置的最小转向速度以克服摩擦。 */
            turn = x_error > 0.0f ? VISION_TURN_MIN_SPEED_RPM : /* 横向误差为正时使用正转向修正；否则使用下一行的负修正。 */
                                   -VISION_TURN_MIN_SPEED_RPM; /* 负横向误差对应负修正，经左右轮减/加后形成相反转向。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    Motion_Control_Set_RPM(drive_speed - turn, drive_speed + turn); /* 把前进和转向合成左右轮目标：左=前进-转向，右=前进+转向。 */
    return 0; /* 本次尚未满足接近完成条件，状态机继续停留在接近状态。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
