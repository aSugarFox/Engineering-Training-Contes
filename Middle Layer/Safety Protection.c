/*
 * 模块简介：中间层：机器人安全检测
 * 职责：集中检查陀螺仪离线、相对启动姿态倾斜和车轮持续堵转，并保存本轮故障类型。
 * 输入与输出：读取陀螺仪、运动命令和编码器累计值，输出故障枚举；不直接操作任务状态或电机。
 * 调用时机与链路：任务开始时记录姿态基准；任务运行期间由状态机每轮调用 Update。
 * 阅读要点：检测与处理分离；本模块报告 STALL，任务状态机再决定进入 ERROR 还是执行安全区释放。
 * 文件角色：本源文件实现安全检测；所有等待均使用毫秒时间差，不阻塞主循环。
 */

#include "Safety Protection.h" /* 引入本模块的故障枚举和接口声明。 */

#include "Board.h" /* 使用统一的系统毫秒时基读取接口。 */
#include "Control Configuration.h" /* 使用姿态超限和堵转检测阈值。 */
#include "Encoder.h" /* 用左右轮累计编码器行程判断5秒内是否真正移动。 */
#include "Gyroscope.h" /* 读取最新姿态角和在线状态。 */
#include "Motion Control.h" /* 读取左右轮目标速度与实际速度快照。 */
#include "Navigation.h" /* 使用跨越正负180度时仍正确的最短角度差。 */

static float pitch_baseline_deg; /* 保存任务开始时的俯仰基准，单位度。 */
static float roll_baseline_deg; /* 保存任务开始时的横滚基准，单位度。 */
static uint8_t attitude_baseline_valid; /* 1表示已经记录本轮任务姿态基准。 */
static uint32_t stall_started_tick; /* 当前5秒堵转检测窗口的起始时间。 */
static int32_t stall_last_left_count, stall_last_right_count;
static uint32_t stall_left_movement, stall_right_movement;
static uint8_t stall_command_mask; /* bit0左轮、bit1右轮；只检查当前被命令转动的轮子。 */
static safety_fault_t current_fault; /* 保存最近一次检测得到的故障类型。 */

static float absolute_float(float value) /* 返回浮点数绝对值，用于目标速度和角度误差判断。 */
{
    return value < 0.0f ? -value : value; /* 负数取反，非负数保持不变。 */
}

static int16_t absolute_int16(int16_t value) /* 返回16位整数绝对值，用于判断开环PWM命令。 */
{
    return value < 0 ? (int16_t)-value : value; /* 负数取反，非负数保持不变。 */
}

static uint32_t count_movement(int32_t current, int32_t previous)
{
    int32_t delta = current - previous;
    return (uint32_t)(delta < 0 ? -delta : delta);
}

static void reset_stall_window(void)
{
    stall_started_tick = 0U;
    stall_last_left_count = 0;
    stall_last_right_count = 0;
    stall_left_movement = 0U;
    stall_right_movement = 0U;
    stall_command_mask = 0U;
}

void Safety_Protection_Init(void) /* 清空姿态基准、堵转计时和当前故障。 */
{
    pitch_baseline_deg = 0.0f; /* 清零尚未使用的俯仰基准。 */
    roll_baseline_deg = 0.0f; /* 清零尚未使用的横滚基准。 */
    attitude_baseline_valid = 0U; /* 初始化后尚未开始任务，因此暂不进行姿态保护。 */
    reset_stall_window(); /* 初始化时没有正在累计的堵转窗口。 */
    current_fault = SAFETY_FAULT_NONE; /* 初始化时没有故障。 */
}

void Safety_Protection_Set_Attitude_Baseline(float pitch_deg, float roll_deg) /* 记录本轮任务启动时的姿态基准。 */
{
    pitch_baseline_deg = pitch_deg; /* 保存启动瞬间俯仰角，后续只比较相对变化。 */
    roll_baseline_deg = roll_deg; /* 保存启动瞬间横滚角，后续只比较相对变化。 */
    attitude_baseline_valid = 1U; /* 标记基准有效，从下一次更新开始执行姿态保护。 */
    reset_stall_window(); /* 新任务开始时清除上一轮可能留下的堵转窗口。 */
    current_fault = SAFETY_FAULT_NONE; /* 新任务开始时清除上一轮故障结果。 */
}

void Safety_Protection_Reset_Stall(void) /* 清除上一运动阶段的堵转计时。 */
{
    reset_stall_window(); /* 新状态重新累计5秒行程，不能沿用上一状态。 */
}

static uint8_t stall_detected(uint8_t monitor_stall) /* 检查被命令转动的车轮在5秒内是否有足够行程。 */
{
    motion_state_t motion; /* 保存一次一致的左右轮目标、实际速度和PWM快照。 */
    uint8_t command_mask = 0U;
    uint8_t stalled;
    int32_t left_count;
    int32_t right_count;
    uint32_t now;

    if (monitor_stall == 0U) /* 当前任务状态不需要堵转保护时直接清除计时。 */
    {
        reset_stall_window(); /* 非运动状态不能累计为堵转。 */
        return 0U; /* 返回未检测到堵转。 */
    }

    Motion_Control_Get_State(&motion); /* 从运动控制模块复制一致的轮速控制快照。 */
    /* 开环看PWM，闭环看目标速度，只标记确实被命令转动的轮子。 */
    if (motion.mode == MOTION_OPEN_LOOP)
    {
        if (absolute_int16(motion.left_pwm) >= MOTOR_STALL_PWM_PERCENT) command_mask |= 0x01U;
        if (absolute_int16(motion.right_pwm) >= MOTOR_STALL_PWM_PERCENT) command_mask |= 0x02U;
    }
    else if (motion.mode == MOTION_SPEED_PID)
    {
        if (absolute_float(motion.left_target) >= MOTOR_STALL_TARGET_COUNTS) command_mask |= 0x01U;
        if (absolute_float(motion.right_target) >= MOTOR_STALL_TARGET_COUNTS) command_mask |= 0x02U;
    }

    if (command_mask == 0U)
    {
        reset_stall_window();
        return 0U;
    }

    now = Board_Get_Tick();
    left_count = Encoder_Get_Left_Count();
    right_count = Encoder_Get_Right_Count();
    if (stall_started_tick == 0U || command_mask != stall_command_mask)
    {
        stall_started_tick = now;
        stall_last_left_count = left_count;
        stall_last_right_count = right_count;
        stall_left_movement = stall_right_movement = 0U;
        stall_command_mask = command_mask;
        return 0U;
    }

    stall_left_movement += count_movement(left_count, stall_last_left_count);
    stall_right_movement += count_movement(right_count, stall_last_right_count);
    stall_last_left_count = left_count;
    stall_last_right_count = right_count;

    if (now - stall_started_tick < MOTOR_STALL_TIMEOUT_MS) return 0U;

    stalled = (uint8_t)(((command_mask & 0x01U) != 0U &&
                         stall_left_movement < MOTOR_STALL_MIN_MOVEMENT_COUNTS) ||
                        ((command_mask & 0x02U) != 0U &&
                         stall_right_movement < MOTOR_STALL_MIN_MOVEMENT_COUNTS));

    /* 每5秒开始一个新窗口；若本窗口不足则本轮立即报告堵转。 */
    stall_started_tick = now;
    stall_left_movement = stall_right_movement = 0U;

    return stalled;
}

void Safety_Protection_Update(uint8_t monitor_stall) /* 更新陀螺仪、姿态和堵转检测结果。 */
{
    const gyroscope_data_t *gyro = Gyroscope_Get_Data(); /* 取得最新姿态角和在线标记。 */

    current_fault = SAFETY_FAULT_NONE; /* 每轮先清空结果，再按优先级检查当前故障。 */
    if (attitude_baseline_valid == 0U) /* 尚未开始任务时不使用零值基准误判倾倒。 */
    {
        reset_stall_window(); /* 未开始任务时也不累计堵转。 */
        return; /* 本轮安全更新结束。 */
    }
    if (gyro->online == 0U) /* 没有新鲜有效陀螺仪帧时禁止自动运动。 */
    {
        current_fault = SAFETY_FAULT_GYRO_OFFLINE; /* 保存具体故障供状态机处理和打印。 */
        return; /* 陀螺仪离线时不继续使用旧角度判断姿态。 */
    }
    if (absolute_float(Navigation_Angle_Error(gyro->pitch, pitch_baseline_deg)) >
        ROBOT_PITCH_EMERGENCY_DEG) /* 俯仰相对启动基准超过限制。 */
    {
        current_fault = SAFETY_FAULT_PITCH; /* 保存俯仰超限故障。 */
        return; /* 已确定更高优先级故障，本轮不再检查堵转。 */
    }
    if (absolute_float(Navigation_Angle_Error(gyro->roll, roll_baseline_deg)) >
        ROBOT_ROLL_EMERGENCY_DEG) /* 横滚相对启动基准超过限制。 */
    {
        current_fault = SAFETY_FAULT_ROLL; /* 保存横滚超限故障。 */
        return; /* 已确定更高优先级故障，本轮不再检查堵转。 */
    }
    if (stall_detected(monitor_stall) != 0U) /* 姿态正常后再检查车轮5秒累计行程。 */
        current_fault = SAFETY_FAULT_STALL; /* 保存堵转故障，由任务状态决定处理方式。 */
}

safety_fault_t Safety_Protection_Get_Fault(void) /* 返回最近一次更新得到的故障类型。 */
{
    return current_fault; /* 只返回检测结果，不在中间层改变任务状态。 */
}
