/*
 * 模块简介：中间层：里程计与地图导航
 * 职责：用编码器平均位移和陀螺仪航向估算 x/y，并提供定角转向、航向保持、定距和到点控制。
 * 输入与输出：位置单位 mm、角度单位度、轮速单位计数/10 ms；0 度朝 +X，90 度朝 +Y。
 * 调用时机与链路：启动任务时载入起点并记录 yaw 基准；状态机主循环更新 pose，再调用对应运动函数设置目标轮速。
 * 阅读要点：当前位置是推算值；编码器比例、起始摆放、轮胎打滑都会影响精度；到点允许误差与转角容差由配置控制。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "Navigation.h" /* 引入中间层：里程计与地图导航的声明和类型；包含头文件本身不会执行函数。 */

#include "Board.h" /* 引入驱动层：板级资源初始化的声明和类型；包含头文件本身不会执行函数。 */
#include "Control Configuration.h" /* 引入中间层参数：反馈控制的声明和类型；包含头文件本身不会执行函数。 */
#include "Encoder.h" /* 引入驱动层：编码器测量的声明和类型；包含头文件本身不会执行函数。 */
#include "Gyroscope.h" /* 引入驱动层：陀螺仪通信的声明和类型；包含头文件本身不会执行函数。 */
#include "Motion Control.h" /* 引入中间层：左右轮速度控制的声明和类型；包含头文件本身不会执行函数。 */

#include <math.h> /* 引入三角函数、开根号等数学接口；包含头文件本身不会执行函数。 */
#include <string.h> /* 引入字符串比较和内存复制/清零接口；包含头文件本身不会执行函数。 */

#define DEG_TO_RAD 0.017453292519943295f /* 角度转弧度的系数 pi/180，供三角函数使用；编译时常量，不会在运行时自动变化。 */

static float clamp_float(float value, float limit) /* 把控制量限制在对称的正负范围内；下面是函数实现。 */
{ /* 开始把控制量限制在对称的正负范围内的函数体。 */
    if (value > limit) return limit; /* 判断：输入值  大于  本次限幅的绝对值上界；成立时：向调用者返回本次限幅的绝对值上界。 */
    if (value < -limit) return -limit; /* 判断：输入值  小于  -本次限幅的绝对值上界；成立时：向调用者返回本次限幅的绝对值上界。 */
    return value; /* 向调用者返回当前输入值或待处理字节。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* 左右轮编码器每圈计数不同，先换成平均物理转速再控制。 */
static float counts_to_average_rpm(float counts_per_10ms)
{
    return counts_per_10ms * WHEEL_RPM_TIMEBASE *
           0.5f * (1.0f / WHEEL_LEFT_COUNTS_PER_REV +
                   1.0f / WHEEL_RIGHT_COUNTS_PER_REV);
}

static void set_navigation_speed(float left_counts_per_10ms,
                                 float right_counts_per_10ms)
{
    Motion_Control_Set_RPM(counts_to_average_rpm(left_counts_per_10ms),
                           counts_to_average_rpm(right_counts_per_10ms));
}

static float absolute_float(float value) /* 取得浮点数绝对值，用于误差大小判断；下面是函数实现。 */
{ /* 开始取得浮点数绝对值，用于误差大小判断的函数体。 */
    return value < 0.0f ? -value : value; /* 按条件选择返回值；?: 左侧条件为真取冒号前的值，否则取冒号后的值。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static int32_t absolute_int32(int32_t value) /* 取得 32 位计数差的绝对值，用于距离或像素差比较；下面是函数实现。 */
{ /* 开始取得 32 位计数差的绝对值，用于距离或像素差比较的函数体。 */
    return value < 0 ? -value : value; /* 按条件选择返回值；?: 左侧条件为真取冒号前的值，否则取冒号后的值。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

float Navigation_Normalize_Angle(float angle) /* 把角度规范到 [-180,180)，处理跨越正负 180 度；下面是函数实现。 */
{ /* 开始把角度规范到 [-180,180)，处理跨越正负 180 度的函数体。 */
    while (angle >= 180.0f) angle -= 360.0f; /* 角度超过上边界时减去整圈，保留等价方向。 */
    while (angle < -180.0f) angle += 360.0f; /* 角度低于下边界时加回整圈，得到 [-180,180) 内的方向。 */
    return angle; /* 向调用者返回待规范化的角度，单位度。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

float Navigation_Angle_Error(float target_angle, float current_angle) /* 计算目标减实际的最短有符号角度差；下面是函数实现。 */
{ /* 开始计算目标减实际的最短有符号角度差的函数体。 */
    return Navigation_Normalize_Angle(target_angle - current_angle); /* 用目标减当前并规范化，避免 179 度到 -179 度被误判为转 358 度。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

float Navigation_Target_Yaw(const navigation_pose_t *pose, /* 用 atan2 计算当前位置指向目标地图点的航向；下面是函数实现。 */
                            float target_x_mm, float target_y_mm) /* 声明/传入目标地图 X 坐标，单位毫米；目标地图 Y 坐标，单位毫米。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    return atan2f(target_y_mm - pose->y_mm, /* 用目标 Y 减当前 Y 作为 atan2 的第一参数；下一行加入 X 差并把弧度换算为度。 */
                  target_x_mm - pose->x_mm) / DEG_TO_RAD; /* 目标 X 减当前 X 为第二参数；atan2 返回弧度，除以 pi/180 后返回地图方向角度。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void load_start_pose(navigation_pose_t *pose, uint8_t start_position) /* 根据起点编号装载地图 x/y 和初始朝向；下面是函数实现。 */
{ /* 开始根据起点编号装载地图 x/y 和初始朝向的函数体。 */
    switch (start_position) /* 根据地图起点编号，范围 1～4选择一个分支执行。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        case 1U: /* 处理此编号对应的模式分支。 */
            pose->x_mm = START_1_X_MM; /* 更新地图横坐标，单位毫米；右侧计算为 START_1_X_MM。 */
            pose->y_mm = START_1_Y_MM; /* 更新地图纵坐标，单位毫米；右侧计算为 START_1_Y_MM。 */
            pose->initial_yaw_deg = START_1_YAW_DEG; /* 更新该出发位规定的初始地图朝向；右侧计算为 START_1_YAW_DEG。 */
            break; /* 退出当前 switch 分支或最近一层循环，不会退出整个程序。 */
        case 2U: /* 处理此编号对应的模式分支。 */
            pose->x_mm = START_2_X_MM; /* 更新地图横坐标，单位毫米；右侧计算为 START_2_X_MM。 */
            pose->y_mm = START_2_Y_MM; /* 更新地图纵坐标，单位毫米；右侧计算为 START_2_Y_MM。 */
            pose->initial_yaw_deg = START_2_YAW_DEG; /* 更新该出发位规定的初始地图朝向；右侧计算为 START_2_YAW_DEG。 */
            break; /* 退出当前 switch 分支或最近一层循环，不会退出整个程序。 */
        case 3U: /* 处理此编号对应的模式分支。 */
            pose->x_mm = START_3_X_MM; /* 更新地图横坐标，单位毫米；右侧计算为 START_3_X_MM。 */
            pose->y_mm = START_3_Y_MM; /* 更新地图纵坐标，单位毫米；右侧计算为 START_3_Y_MM。 */
            pose->initial_yaw_deg = START_3_YAW_DEG; /* 更新该出发位规定的初始地图朝向；右侧计算为 START_3_YAW_DEG。 */
            break; /* 退出当前 switch 分支或最近一层循环，不会退出整个程序。 */
        case 4U: /* 处理此编号对应的模式分支。 */
        default: /* 没有匹配到前面的分支时使用默认处理。 */
            pose->x_mm = START_4_X_MM; /* 更新地图横坐标，单位毫米；右侧计算为 START_4_X_MM。 */
            pose->y_mm = START_4_Y_MM; /* 更新地图纵坐标，单位毫米；右侧计算为 START_4_Y_MM。 */
            pose->initial_yaw_deg = START_4_YAW_DEG; /* 更新该出发位规定的初始地图朝向；右侧计算为 START_4_YAW_DEG。 */
            break; /* 退出当前 switch 分支或最近一层循环，不会退出整个程序。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    pose->yaw_deg = pose->initial_yaw_deg; /* 载入起点时先把地图航向设为该起点规定的朝向。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Navigation_Initialize_Pose(navigation_pose_t *pose, uint8_t start_position) /* 载入起点并记录当前陀螺仪与编码器基准；下面是函数实现。 */
{ /* 开始载入起点并记录当前陀螺仪与编码器基准的函数体。 */
    const gyroscope_data_t *gyro = Gyroscope_Get_Data(); /* 保存/定义陀螺仪最新姿态结构体的只读指针；初值来自 Gyroscope_Get_Data()。 */

    memset(pose, 0, sizeof(*pose)); /* 按指定字节值初始化整段内存；这里通常用 0 清空状态。 */
    load_start_pose(pose, start_position); /* 根据起点编号装载地图 x/y 和初始朝向。 */
    pose->gyro_zero_deg = gyro->yaw; /* 把当前陀螺仪原始 yaw 记作基准，后续只使用其相对变化。 */
    pose->last_left_count = Encoder_Get_Left_Count(); /* 保存启动时左轮累计计数，防止把启动前转动计入新地图位移。 */
    pose->last_right_count = Encoder_Get_Right_Count(); /* 保存启动时右轮累计计数，建立同一段里程基准。 */
    pose->initialized = 1U; /* 将导航位姿是否已经建立基准设为 1，表示已成立/已准备。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Navigation_Update_Pose(navigation_pose_t *pose) /* 用两轮平均增量和陀螺仪航向更新地图位置；下面是函数实现。 */
{ /* 开始用两轮平均增量和陀螺仪航向更新地图位置的函数体。 */
    const gyroscope_data_t *gyro = Gyroscope_Get_Data(); /* 保存/定义陀螺仪最新姿态结构体的只读指针；初值来自 Gyroscope_Get_Data()。 */
    int32_t left_count; /* 保存/定义左轮当前累计编码器计数。 */
    int32_t right_count; /* 保存/定义右轮当前累计编码器计数。 */
    int32_t left_delta; /* 保存/定义左轮相对本次基准的计数变化。 */
    int32_t right_delta; /* 保存/定义右轮相对本次基准的计数变化。 */
    float distance_mm; /* 保存/定义本次或目标行程，单位毫米。 */
    float yaw_rad; /* 保存/定义用于 sin/cos 运算的航向弧度。 */

    if (pose->initialized == 0U || gyro->online == 0U) return; /* 尚未设置起点或陀螺仪离线时，本次不推算地图位置。 */

    left_count = Encoder_Get_Left_Count(); /* 更新左轮当前累计编码器计数；数据来源：读取左轮累计有符号计数。 */
    right_count = Encoder_Get_Right_Count(); /* 更新右轮当前累计编码器计数；数据来源：读取右轮累计有符号计数。 */
    left_delta = left_count - pose->last_left_count; /* 左轮本次新增计数=当前累计值-上次地图更新保存值。 */
    right_delta = right_count - pose->last_right_count; /* 右轮按相同方式求本次新增计数，倒车时可为负。 */
    pose->last_left_count = left_count; /* 本次累计左计数成为下一次更新的比较基准。 */
    pose->last_right_count = right_count; /* 同步更新右计数基准，避免重复累计同一段位移。 */

    pose->yaw_deg = Navigation_Normalize_Angle( /* 开始计算地图航向，并把最终角度规范到 [-180,180)。 */
        pose->initial_yaw_deg + /* 地图航向以配置的起点朝向为基础，不直接等于陀螺仪原始 yaw。 */
        ROBOT_GYRO_YAW_SIGN * /* 用配置符号修正陀螺仪安装导致的角度增减方向。 */
        Navigation_Angle_Error(gyro->yaw, pose->gyro_zero_deg)); /* 加上原始 yaw 相对启动基准的最短角度变化，形成当前地图航向。 */

    distance_mm = ((float)left_delta + (float)right_delta) / /* 先把左右轮有符号新增计数相加，下一行求平均并换算毫米。 */
                  (2.0f * ROBOT_ENCODER_COUNTS_PER_MM); /* 除以 2 取两轮平均，再除每毫米计数得到本次车体前进距离。 */
    yaw_rad = pose->yaw_deg * DEG_TO_RAD; /* 把地图角度转换为弧度，sin/cos 接口使用弧度。 */
    pose->x_mm += distance_mm * cosf(yaw_rad); /* 把本次位移沿航向投影到 X 轴并累计到地图横坐标。 */
    pose->y_mm += distance_mm * sinf(yaw_rad); /* 把本次位移沿航向投影到 Y 轴；倒车负位移会自然反向更新。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Navigation_Begin_Segment(int32_t *left_start, int32_t *right_start, /* 记录当前两轮累计计数及航向，作为本段运动起点；下面是函数实现。 */
                              float *segment_yaw_deg, /* 声明/传入本段定距行驶需要保持的航向。 */
                              const navigation_pose_t *pose) /* 声明/传入导航位姿，包含地图坐标、航向与里程计基准。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    *left_start = Encoder_Get_Left_Count(); /* 更新本段左轮累计计数起点；数据来源：读取左轮累计有符号计数。 */
    *right_start = Encoder_Get_Right_Count(); /* 更新本段右轮累计计数起点；数据来源：读取右轮累计有符号计数。 */
    *segment_yaw_deg = pose->yaw_deg; /* 更新本段定距行驶需要保持的航向；右侧计算为 当前地图航向。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

float Navigation_Segment_Distance(int32_t left_start, int32_t right_start) /* 取两轮中较小的累计行程换算本段毫米数；下面是函数实现。 */
{
    /* 两轮都走够才算完成，避免单轮空转让定距动作提前结束。 */
    int32_t left = Encoder_Get_Left_Count() - left_start;
    int32_t right = Encoder_Get_Right_Count() - right_start;

    left = absolute_int32(left);
    right = absolute_int32(right);
    return (float)(left < right ? left : right) /
           ROBOT_ENCODER_COUNTS_PER_MM;
}

/* 共用转向计算；普通导航和推点转向分别传入各自参数。 */
static uint8_t update_turn_with_limits(float target_yaw_deg, float current_yaw_deg,
                                       uint32_t *stable_tick, float min_speed,
                                       float max_speed, float kp, float tolerance_deg)
{
    float error = Navigation_Angle_Error(target_yaw_deg, current_yaw_deg);
    float speed;

    if (absolute_float(error) <= tolerance_deg)
    {
        Motion_Control_Stop();
        if (*stable_tick == 0U) *stable_tick = Board_Get_Tick();
        return (uint8_t)(Board_Get_Tick() - *stable_tick >= NAV_TURN_SETTLE_MS);
    }

    *stable_tick = 0U;
    speed = absolute_float(error) * kp;
    if (speed < min_speed) speed = min_speed;
    if (speed > max_speed) speed = max_speed;

    if (error > 0.0f)
        set_navigation_speed(-speed, speed); /* 增大航向：左轮后退、右轮前进。 */
    else
        set_navigation_speed(speed, -speed); /* 减小航向：左轮前进、右轮后退。 */
    return 0U;
}

uint8_t Navigation_Update_Turn(float target_yaw_deg, float current_yaw_deg,
                               uint32_t *stable_tick)
{
    return update_turn_with_limits(target_yaw_deg, current_yaw_deg, stable_tick,
                                   NAV_TURN_MIN_SPEED_COUNTS, NAV_TURN_MAX_SPEED_COUNTS,
                                   NAV_TURN_KP, NAV_TURN_TOLERANCE_DEG);
}

uint8_t Navigation_Update_Push_Turn(float target_yaw_deg, float current_yaw_deg,
                                    uint32_t *stable_tick)
{
    return update_turn_with_limits(target_yaw_deg, current_yaw_deg, stable_tick,
                                   NAV_PUSH_TURN_MIN_SPEED_COUNTS, NAV_PUSH_TURN_MAX_SPEED_COUNTS,
                                   NAV_PUSH_TURN_KP, NAV_PUSH_TURN_TOLERANCE_DEG);
}

void Navigation_Drive_With_Heading(float speed, float target_yaw_deg, /* 用航向误差修正左右轮速度，保持给定方向行驶；下面是函数实现。 */
                                   float current_yaw_deg) /* 声明/传入当前地图航向，单位度。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    float correction = clamp_float( /* 保存/定义左右轮差速修正量，单位计数/10 ms；初值来自 clamp_float(。 */
        Navigation_Angle_Error(target_yaw_deg, current_yaw_deg) * /* 计算目标减实际的最短有符号角度差。 */
        NAV_YAW_HOLD_KP, /* 继续上一行的参数或运算：直行航向误差到左右轮差速修正的比例增益。 */
        NAV_YAW_CORRECTION_LIMIT); /* 继续上一行的参数或运算：直行航向修正绝对值上限，计数/10 ms。 */

    set_navigation_speed(speed - correction, speed + correction); /* 保持基础前进/后退速度，同时用左右差速消除航向误差。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Navigation_Drive_With_Heading_RPM(float speed_rpm, float target_yaw_deg,
                                       float current_yaw_deg)
{
    float correction_rpm = clamp_float(
        Navigation_Angle_Error(target_yaw_deg, current_yaw_deg) * NAV_YAW_HOLD_KP_RPM,
        NAV_YAW_CORRECTION_LIMIT_RPM);

    Motion_Control_Set_RPM(speed_rpm - correction_rpm, speed_rpm + correction_rpm);
}

uint8_t Navigation_Update_Distance(float distance_mm, float current_distance_mm, /* 走够指定路程则停车返回 1，否则继续按航向行驶；下面是函数实现。 */
                                   float speed, float target_yaw_deg, /* 声明/传入轮速目标或反馈，运动模块单位为计数/10 ms；期望地图航向，单位度。 */
                                   float current_yaw_deg) /* 声明/传入当前地图航向，单位度。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    if (current_distance_mm >= distance_mm) /* 本段累计轮子行程达到要求距离，结束这一段定距动作。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        Motion_Control_Stop(); /* 立即清零左右 PWM 和目标，退出速度闭环。 */
        return 1U; /* 返回 1，表示此检查成立/动作完成/已取得数据；由调用者进入对应后续流程。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    Navigation_Drive_With_Heading(speed, target_yaw_deg, current_yaw_deg); /* 用航向误差修正左右轮速度，保持给定方向行驶。 */
    return 0U; /* 返回 0，表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

uint8_t Navigation_Update_Point(const navigation_pose_t *pose, /* 按目标地图点计算方向并行驶，到允许半径内停车返回 1；下面是函数实现。 */
                                float target_x_mm, float target_y_mm) /* 声明/传入目标地图 X 坐标，单位毫米；目标地图 Y 坐标，单位毫米。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    float dx = target_x_mm - pose->x_mm; /* 保存/定义横向坐标差，单位随所在导航/视觉模块而定；初值来自 目标地图 X 坐标 - 地图横坐标。 */
    float dy = target_y_mm - pose->y_mm; /* 保存/定义纵向坐标差，单位随所在导航/视觉模块而定；初值来自 目标地图 Y 坐标 - 地图纵坐标。 */
    /*
     * 保存/定义坐标距离或候选差值，用于到点/关联判断；初值来自 sqrtf(横向坐标差 * 横向坐标差 + 纵向坐标差
     * * 纵向坐标差)。
     */
    float distance = sqrtf(dx * dx + dy * dy);
    float desired_yaw; /* 保存/定义当前位置指向目标点的航向。 */
    float heading_error; /* 保存/定义目标方向与当前地图航向的最短角差。 */
    float correction; /* 保存/定义左右轮差速修正量，单位计数/10 ms。 */

    if (distance <= NAV_POINT_TOLERANCE_MM) /* 当前位置进入目标点允许半径，停车并向状态机报告到点。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        Motion_Control_Stop(); /* 立即清零左右 PWM 和目标，退出速度闭环。 */
        return 1U; /* 返回 1，表示此检查成立/动作完成/已取得数据；由调用者进入对应后续流程。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    desired_yaw = atan2f(dy, dx) / DEG_TO_RAD; /* 由目标坐标差求方向弧度，再除弧度系数转换成角度。 */
    heading_error = Navigation_Angle_Error(desired_yaw, pose->yaw_deg); /* 求当前位置应朝方向与当前车头方向的最短差值。 */
    correction = clamp_float(heading_error * NAV_YAW_HOLD_KP, /* 更新左右轮差速修正量，单位计数/10 ms；数据来源：把控制量限制在对称的正负范围内。 */
                             NAV_YAW_CORRECTION_LIMIT); /* 继续上一行的参数或运算：直行航向修正绝对值上限，计数/10 ms。 */

    if (absolute_float(heading_error) > NAV_DRIVE_MAX_HEADING_ERROR_DEG) /* 方向偏得太多时先原地转向，避免一边大角偏转一边冲向目标。 */
        set_navigation_speed(-correction, correction); /* 仅输出左右相反的航向修正，没有前进分量。 */
    else /* 前一个 if 条件不成立时执行下面的处理。 */
        set_navigation_speed(NAV_DRIVE_SPEED_COUNTS - correction, /* 方向已接近目标，左轮使用基础导航速度减去纠偏量。 */
                                 NAV_DRIVE_SPEED_COUNTS + correction); /* 右轮使用基础速度加纠偏量；当前到点路径未按剩余距离提前减速。 */
    return 0U; /* 返回 0，表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
