/*
 * 模块简介：中间层：左右轮速度控制
 * 职责：维护停车、直接 PWM 和速度 PID 三种模式，统一向 Motor 输出左右轮控制量。
 * 输入与输出：Set_Speed 输入计数/10 ms，Set_PWM 输入有符号百分比；motion 保存目标、实际速度及最终 PWM。
 * 调用时机与链路：主循环设目标；TIM6 先采样编码器，再调用 Update 执行 PI/PID、前馈、限幅和 PWM 缓变。
 * 阅读要点：速度闭环缓变当前每 10 ms 最多变化 2 个百分点；直接 PWM 与停车接口不经过该缓变。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

#ifndef __MOTION_CONTROL_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __MOTION_CONTROL_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#include <stdint.h> /* 引入固定宽度整数类型，如 uint8_t、int32_t；包含头文件本身不会执行函数。 */

typedef enum /* 定义枚举类型，用有意义的名字表示模式/状态，避免直接使用裸数字。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    MOTOR_STOP = 0, /* 停止方向标记；枚举名称代表一个离散状态/编号。 */
    MOTOR_FORWARD, /* 前进方向标记；枚举名称代表一个离散状态/编号。 */
    MOTOR_BACKWARD /* 后退方向标记；枚举名称代表一个离散状态/编号。 */
} motor_dir_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

typedef enum { WHEEL_LEFT = 0, WHEEL_RIGHT } wheel_id_t; /* 定义枚举类型，用有意义的名字表示模式/状态，避免直接使用裸数字。 */
typedef enum { MOTION_STOP = 0, MOTION_OPEN_LOOP, MOTION_SPEED_PID } motion_mode_t; /* 定义枚举类型，用有意义的名字表示模式/状态，避免直接使用裸数字。 */

typedef struct /* 定义结构体类型，把相关状态字段组织在一起供模块传递和保存。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    float kp, ki, kd; /* 保存/定义比例增益，决定当前误差的修正力度；每次调用的积分增益，固定控制周期下使用；对反馈变化量的微分增益。 */
} wheel_pid_gains_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

typedef struct /* 定义结构体类型，把相关状态字段组织在一起供模块传递和保存。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    motion_mode_t mode; /* 保存/定义运动或外设工作模式。 */
    float left_target, right_target;   /* 编码器计数 / 10 ms，正值为车头前进。 */ /* 保存/定义左轮目标轮速，计数/10 ms；右轮目标轮速，计数/10 ms。 */
    int16_t left_speed, right_speed;   /* 同周期的实际编码器增量。 */ /* 保存/定义左轮实际轮速，计数/10 ms；右轮实际轮速，计数/10 ms。 */
    int16_t left_pwm, right_pwm;       /* PID 限幅、取整后的实际指令，单位 %。 */ /* 保存/定义左轮有符号 PWM 指令，百分比；右轮有符号 PWM 指令，百分比。 */
    uint8_t left_boost, right_boost;   /* 1 表示该轮正在使用启动/堵转助力，0 表示正常 PID。 */
} motion_state_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

void Motion_Control_Init(void); /* 初始化左右轮 PID，清零运动输出，再启动电机 PWM；这里只声明接口，调用时才执行。 */
/* 开环占空比百分数：-100~100，正负表示方向，0 停止。 */
/* 切换到开环/停车模式，清 PID 和速度目标后立即输出 PWM；这里只声明接口，调用时才执行。 */
void Motion_Control_Set_PWM(int16_t left_percent, int16_t right_percent);
/* 保存轮速目标；停车、反向或切模式时清除对应 PID 历史和旧输出；这里只声明接口，调用时才执行。 */
void Motion_Control_Set_Speed(float left_counts, float right_counts);
void Motion_Control_Set_RPM(float left_rpm, float right_rpm); /* 输入左右轮目标转速，内部换算为各自计数/10 ms 后进入 PID。 */
void Motion_Control_Set_PID(wheel_id_t wheel, const wheel_pid_gains_t *gains); /* 在临界区修改一侧轮速 PID 增益并清历史状态；这里只声明接口，调用时才执行。 */
void Motion_Control_Get_PID(wheel_id_t wheel, wheel_pid_gains_t *gains); /* 在临界区复制一侧轮速 PID 参数；这里只声明接口，调用时才执行。 */
void Motion_Control_Get_State(motion_state_t *state); /* 在临界区复制一致的运动目标、实际速度和 PWM 快照；这里只声明接口，调用时才执行。 */
void Motion_Control_Stop(void); /* 立即清零左右 PWM 和目标，退出速度闭环；这里只声明接口，调用时才执行。 */
/* 仅在 TIM6 的 10 ms 中断中、Encoder_Update 后调用一次。 */
void Motion_Control_Update(void); /* TIM6 中读取实际轮速，执行闭环并通过缓变更新 PWM；这里只声明接口，调用时才执行。 */

#endif /* 结束这一组条件编译或头文件重复包含保护。 */

