/*
 * 模块简介：应用层：比赛任务状态机
 * 职责：决定出发、搜索、粗接近、相机下降、细接近、夹持、检查、后退、运送零点、推进释放和退出的顺序。
 * 输入与输出：输入为视觉消息、固定队伍/起点、导航位姿与电机反馈；输出为轮速目标、舵机脉宽、视觉命令和任务日志。
 * 调用时机与链路：Application_Update 每轮推进一小步；change_state 记录时间、停车并执行进入动作，
 * 等待通过毫秒差判断。
 * 阅读要点：当前位置是编码器/陀螺仪推算值。细接近后先查蓝色再闭爪；推进超时/堵转也会释放；
 * 这些现有行为在对应行注明，并非注释已修复。
 * 文件角色：本源文件实现模块功能；逐行注释说明当前行为，未改变参数和控制流程。
 */

#include "Task State Machine.h" /* 引入应用层：比赛任务状态机的声明和类型；包含头文件本身不会执行函数。 */
#include "Configuration Parameters.h" /* 引入应用层：旧配置兼容入口的声明和类型；包含头文件本身不会执行函数。 */
#include "Motion Control.h" /* 引入中间层：左右轮速度控制的声明和类型；包含头文件本身不会执行函数。 */
#include "Safety Protection.h" /* 引入中间层：安全故障检测结果与更新接口。 */
#include "Encoder.h" /* 引入驱动层：编码器测量的声明和类型；包含头文件本身不会执行函数。 */
#include "Gyroscope.h" /* 引入驱动层：陀螺仪通信的声明和类型；包含头文件本身不会执行函数。 */
#include "Vision Receiver.h" /* 引入驱动层：视觉串口协议的声明和类型；包含头文件本身不会执行函数。 */
#include "PWM Servo.h" /* 引入驱动层：三路舵机脉宽的声明和类型；包含头文件本身不会执行函数。 */
#include "Navigation.h" /* 引入中间层：里程计与地图导航的声明和类型；包含头文件本身不会执行函数。 */
#include "Vision Control.h" /* 引入中间层：图像目标接近的声明和类型；包含头文件本身不会执行函数。 */
#include "Debug.h" /* 引入应用层：调试命令与运行日志的声明和类型；包含头文件本身不会执行函数。 */
#include <string.h> /* 引入字符串比较和内存复制/清零接口；包含头文件本身不会执行函数。 */
#include <math.h> /* 计算到点距离和出发方向的行程投影。 */
#include "Other.h" /* 读取已消抖的队伍/发车按键和起点拨码。 */

typedef enum /* 定义枚举类型，用有意义的名字表示模式/状态，避免直接使用裸数字。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    CARGO_ZONE_NONE = 0, /* 当前没有确认的合规货物；枚举名称代表一个离散状态/编号。 */
    CARGO_ZONE_MATERIAL, /* 当前货物属于材料区；枚举名称代表一个离散状态/编号。 */
    CARGO_ZONE_INJURED /* 当前货物属于伤员区；枚举名称代表一个离散状态/编号。 */
} cargo_zone_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

typedef struct /* 定义结构体类型，把相关状态字段组织在一起供模块传递和保存。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    task_target_t type; /* 保存/定义物块类别或消息类型。 */
    int32_t x; /* 保存/定义目标图像横坐标，单位像素。 */
    int32_t y; /* 保存/定义目标图像纵坐标，单位像素。 */
    uint32_t tick; /* 保存/定义本次记录的毫秒时间。 */
    uint8_t valid; /* 保存/定义当前数据是否满足使用条件。 */
    uint8_t stable_frames; /* 保存/定义连续稳定观测/调用次数，具体计数来源见更新函数。 */
} target_observation_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

static task_context_t task; /* 保存/定义任务上下文，保存状态、队伍、物块类别和载货信息。 */
static navigation_pose_t pose; /* 保存/定义导航位姿，包含地图坐标、航向与里程计基准。 */
static target_observation_t target; /* 当前正在追踪的物块。 */
static target_observation_t jump_target; /* 同类坐标大跳时，连续两帧确认后才接管。 */
static target_observation_t zone_target; /* 当前己方安全区分区观测；像素坐标不参与地图里程计算。 */
static target_observation_t target_candidates[VISION_CANDIDATE_COUNT]; /* 保存/定义候选物块数组，按类别与坐标关联，不含独立物块 ID。 */
/* 探查只暂存候选，确认两帧才换目标；低位重试不重置换目标次数。 */
typedef enum { PROBE_IDLE = 0, PROBE_SCANNING, PROBE_RESTORE, PROBE_SETTLING } target_probe_phase_t;
static target_probe_phase_t target_probe_phase;
static target_observation_t probe_target;
static task_target_t probe_type;
static uint32_t target_probe_tick, last_target_probe_tick;
static uint8_t target_switch_used; /* 每轮抓取最多真正切换一次高价值目标；探查失败不消耗机会。 */
static uint8_t target_identity_locked; /* 漏检保留原坐标关联；更换视角后重新建锁。 */
static cargo_zone_t cargo_zone; /* 保存/定义当前确认货物应送往的区域类型。 */

static uint32_t state_started_tick; /* 保存/定义当前状态开始时的毫秒时间。 */
static uint32_t last_team_tx_tick; /* 保存/定义最近一次队伍/重置指令发送时间。 */
static uint32_t turn_stable_tick; /* 保存/定义进入转角容差范围后的稳定计时起点。 */
static uint8_t team_selected; /* 保存/定义队伍是否已经选定。 */
static uint8_t previous_buttons; /* 用于识别新按下的边沿，长按不会重复发车。 */
static uint8_t team_sent, vision_reset_pending; /* 保存/定义本轮是否已经成功发送队伍指令；是否需要先发送视觉重置指令。 */
static uint8_t command_sent; /* 保存/定义本状态的命令/分段动作标记，进入状态时清零。 */
static uint8_t return_to_search_point; /* 尚未完成的找寻点导航；到点或确认抓取成功才清零。 */
static uint8_t initial_scatter_pending;
static uint8_t stop_after_search_point; /* 完成一轮后，抵达地图中心就停车。 */
static uint8_t search_after_safe_turn; /* 投放退出后先转离安全区，转向完成才重新开启物块识别。 */
static uint8_t delivery_success; /* 保存/定义是否按当前距离/检测条件判定本次运送成功。 */
static uint8_t ramp_seen; /* 保存/定义本段推进是否观察到足够的俯仰变化。 */
static float safe_push_before_release_mm; /* 本轮按阵营和货物类别锁存的推进距离；正常退出和异常后退都沿用。 */
static float pitch_baseline_deg; /* 保存/定义启动时俯仰基准，单位度。 */
static float search_last_yaw_deg; /* 保存/定义上一轮搜索累计角度时使用的地图航向。 */
static float search_accumulated_deg; /* 保存/定义本次搜索累计转动角度的绝对值之和。 */
static int8_t search_direction; /* 保存/定义搜索转向符号，用于丢失目标后的反向扫描。 */
static float nav_target_x_mm; /* 保存/定义导航目标点地图 X 坐标，单位毫米。 */
static float nav_target_y_mm; /* 保存/定义导航目标点地图 Y 坐标，单位毫米。 */
static float nav_target_yaw_deg; /* 保存/定义当前导航或对正入口的目标航向，单位度。 */
static float segment_yaw_deg; /* 保存/定义本段定距行驶需要保持的航向。 */
static int32_t segment_left_start; /* 保存/定义本段开始时左轮累计计数。 */
static int32_t segment_right_start; /* 保存/定义本段开始时右轮累计计数。 */
static uint8_t block_search_active; /* 同一数字搜索模式跨状态复用。 */
static task_target_t block_search_type;
static uint32_t block_search_tick; /* 实际发送时间，不随状态切换重置。 */
static uint32_t command_sent_tick; /* 保存/定义本次抓取检查命令发出时间。 */
static uint32_t mission_debug_tick; /* 保存/定义上次周期任务日志的时间。 */
static vision_grab_result_t grab_result; /* 保存/定义最新视觉抓取结果枚举。 */
static int32_t grab_count; /* 保存/定义视觉报告的夹爪内物块数量。 */
static int32_t grab_normal_count, grab_core_count; /* 视觉报告的普通/核心物资数量。 */
static int32_t grab_injured_count, grab_danger_count; /* 视觉报告的伤员/危险目标数量。 */
static uint8_t grab_result_pending; /* 保存/定义是否有待处理的抓取结果。 */
static uint8_t grab_check_attempts; /* 保存/定义本状态已经发送抓取检查的次数。 */
static uint32_t last_valid_target_tick; /* 最近可靠目标的时间，用于同类重获。 */
static uint32_t last_approach_target_tick; /* 防止同一视觉帧被重复算作多次到位。 */
static task_state_t recovery_resume_state; /* 脱困后继续的任务。 */
static task_state_t sensor_resume_state; /* 等待传感器前的任务。 */
static float recovery_turn_yaw_deg;
static float recovery_turn_remaining_deg;
static float recovery_last_yaw_deg;
static float mission_start_x_mm, mission_start_y_mm;
static float recovery_back_distance_mm;
static int8_t recovery_direction;
static uint8_t zone_recheck_pending; /* 视觉明确要求有效抓取结果时，才重新确认货物。 */
static uint8_t target_motion_blocked; /* 原目标持续丢失后停止运动，等待重新全局搜索。 */
static uint8_t target_no_target_frames; /* 当前接近阶段连续未看到物块的帧数。 */
static uint8_t fine_edge_frames, fine_realign_attempts;
static uint32_t vision_shake_started_tick, vision_shake_last_switch_tick;
static int8_t vision_shake_last_direction;
static uint8_t vision_shake_switch_count;
static uint32_t vision_progress_started_tick; /* 当前接近阶段最近一次取得明显纵向进展的时间。 */
static int32_t vision_progress_anchor_y; /* 本轮进度检查的目标底边Y基准；负数表示尚未收到有效目标。 */
static uint8_t separate_restart_global; /* 撞散完成后是否抬高摄像头并重新选择目标。 */
static uint8_t zone_command_active; /* FIND_ZONE 已发出，找区/对准切换不重发。 */
static uint32_t zone_last_seen_tick;
static float zone_search_center_deg, zone_search_range_deg;
static int8_t zone_scan_direction;
static uint8_t zone_scan_sides;
static uint8_t zone_loss_cycles; /* 连续完整扫描或对准丢失的轮数。 */
static uint8_t separate_recovery_attempts; /* 撞散后退堵转时只转向重试一次。 */

static void start_recovery(task_state_t failed_state, const char *reason);
static uint8_t state_is_recovering(task_state_t state);
static void start_push_point_retry(const char *reason);


static float absolute_float(float value) /* 取得浮点数绝对值，用于误差大小判断；下面是函数实现。 */
{ /* 开始取得浮点数绝对值，用于误差大小判断的函数体。 */
    return value < 0.0f ? -value : value; /* 按条件选择返回值；?: 左侧条件为真取冒号前的值，否则取冒号后的值。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* 清除本轮视觉左右摇头检测；每次状态切换都会重新计时。 */
static void reset_vision_head_shake(void)
{
    vision_shake_started_tick = 0U;
    vision_shake_last_switch_tick = 0U;
    vision_shake_last_direction = 0;
    vision_shake_switch_count = 0U;
}

/* 只有目标横向误差在容差外反复跨过中心线，才认为正在持续摇头。 */
static uint8_t update_vision_head_shake(uint32_t now, float x_error,
                                        float deadband_px)
{
    int8_t direction;

    if (absolute_float(x_error) <= deadband_px)
    {
        if (vision_shake_last_switch_tick != 0U &&
            now - vision_shake_last_switch_tick >= VISION_SHAKE_RESET_MS)
            reset_vision_head_shake();
        return 0U;
    }

    direction = x_error > 0.0f ? 1 : -1;
    if (vision_shake_last_direction == 0)
    {
        vision_shake_last_direction = direction;
        return 0U;
    }

    if (vision_shake_last_switch_tick != 0U &&
        now - vision_shake_last_switch_tick >= VISION_SHAKE_RESET_MS)
    {
        reset_vision_head_shake();
        vision_shake_last_direction = direction;
        return 0U;
    }

    if (direction == vision_shake_last_direction) return 0U;

    vision_shake_last_direction = direction;
    vision_shake_last_switch_tick = now;
    if (vision_shake_switch_count == 0U) vision_shake_started_tick = now;
    if (vision_shake_switch_count < 255U) ++vision_shake_switch_count;

    return (uint8_t)(vision_shake_switch_count >= VISION_SHAKE_MIN_SWITCHES &&
                     now - vision_shake_started_tick >= VISION_SHAKE_TIMEOUT_MS);
}

/* 每次切换接近状态后重新记录纵向进度，避免沿用上一视角的Y坐标。 */
static void reset_vision_progress(void)
{
    vision_progress_started_tick = 0U;
    vision_progress_anchor_y = -1;
}

/* 目标底边Y长期没有增加，说明物块被挡住或车体无法继续靠近。 */
static uint8_t update_vision_progress(uint32_t now, int32_t target_y)
{
    if (vision_progress_anchor_y < 0)
    {
        vision_progress_anchor_y = target_y;
        vision_progress_started_tick = now;
        return 0U;
    }
    if (target_y >= vision_progress_anchor_y + VISION_PROGRESS_MIN_Y_PX)
    {
        vision_progress_anchor_y = target_y;
        vision_progress_started_tick = now;
        return 0U;
    }
    return (uint8_t)(now - vision_progress_started_tick >= VISION_PROGRESS_TIMEOUT_MS);
}

static int32_t absolute_int32(int32_t value) /* 取得 32 位计数差的绝对值，用于距离或像素差比较；下面是函数实现。 */
{ /* 开始取得 32 位计数差的绝对值，用于距离或像素差比较的函数体。 */
    return value < 0 ? -value : value; /* 按条件选择返回值；?: 左侧条件为真取冒号前的值，否则取冒号后的值。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static task_target_t parse_target_type(const char *label) /* 把视觉标签转换为任务物块类别；下面是函数实现。 */
{ /* 开始把视觉标签转换为任务物块类别的函数体。 */
    /*
     * 判断：比较字符串(label, 视觉协议中绿色普通物资的标签字符串)  等于  0；字符串比较返回 0 表示匹配；
     * 成立时：向调用者返回绿色普通物资。
     */
    if (strcmp(label, VISION_LABEL_NORMAL) == 0) return TASK_TARGET_NORMAL;
    /*
     * 判断：比较字符串(label, 视觉协议中黑色核心物资的标签字符串)  等于  0；字符串比较返回 0 表示匹配；
     * 成立时：向调用者返回黑色核心物资。
     */
    if (strcmp(label, VISION_LABEL_CORE) == 0) return TASK_TARGET_CORE;
    /*
     * 判断：比较字符串(label, 视觉协议中橘色伤员的标签字符串)  等于  0；字符串比较返回 0 表示匹配；
     * 成立时：向调用者返回橘色伤员。
     */
    if (strcmp(label, VISION_LABEL_INJURED) == 0) return TASK_TARGET_INJURED;
    /*
     * 判断：比较字符串(label, 视觉协议中危险物块的标签字符串)  等于  0；字符串比较返回 0 表示匹配；
     * 成立时：向调用者返回浅蓝色危险物块。
     */
    if (strcmp(label, VISION_LABEL_DANGER) == 0) return TASK_TARGET_DANGER;
    return TASK_TARGET_NONE; /* 向调用者返回未选定物块类别。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* 首趟只找绿色；后续按已选类别发送数字搜索命令。 */
static HAL_StatusTypeDef send_block_search(task_target_t type)
{
    if (task.first_green_delivered == 0U)
        type = TASK_TARGET_NORMAL;
    switch (type)
    {
        case TASK_TARGET_NORMAL: return Vision_Receiver_Send_Raw("2");
        case TASK_TARGET_INJURED: return Vision_Receiver_Send_Raw("3");
        case TASK_TARGET_CORE: return Vision_Receiver_Send_Raw("4");

        default: return Vision_Receiver_Send_Raw("1");
    }
}

static void send_block_search_once(task_target_t type)
{
    if (command_sent != 0U || target_probe_phase != PROBE_IDLE) return;
    if (task.first_green_delivered == 0U) type = TASK_TARGET_NORMAL;

    if (block_search_active == 0U || block_search_type != type)
    {
        if (send_block_search(type) != HAL_OK) return;
        block_search_active = 1U;
        block_search_type = type;
        block_search_tick = HAL_GetTick();
        if (task.state == TASK_COARSE_APPROACH || task.state == TASK_FINE_APPROACH)
            target.stable_frames = 0U; /* 只有实际切换类别才重新累计稳定帧。 */
    }
    command_sent = 1U;
    command_sent_tick = block_search_tick;
}

static uint8_t target_is_material(task_target_t type) /* 判断是否属于普通或核心物资；下面是函数实现。 */
{ /* 开始判断是否属于普通或核心物资的函数体。 */
    return (uint8_t)(type == TASK_TARGET_NORMAL || type == TASK_TARGET_CORE); /* 向调用者返回物块类别或消息类型；绿色普通物资。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t target_is_allowed(task_target_t type) /* 依据首趟绿色和载货类型规则筛除当前不允许追踪的类别；下面是函数实现。 */
{ /* 开始依据首趟绿色和载货类型规则筛除当前不允许追踪的类别的函数体。 */
    /*
     * 判断：目标类别  等于  “未选定物块类别”  或者  目标类别  等于  “浅蓝色危险物块”；成立时：返回 0，
     * 表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理；|| 表示满足其中一个条件即可。
     */
    if (type == TASK_TARGET_NONE || type == TASK_TARGET_DANGER) return 0U;
    if (task.first_green_delivered == 0U) /* 判断：首趟普通绿色物资是否已按任务逻辑完成运送  等于  0U；条件成立才执行对应语句或下一代码块。 */
        return (uint8_t)(type == TASK_TARGET_NORMAL); /* 向调用者返回物块类别或消息类型；绿色普通物资。 */
    /*
     * 判断：当前确认货物应送往的区域类型  等于  “当前货物属于伤员区”；成立时：返回 0，
     * 表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。
     */
    if (cargo_zone == CARGO_ZONE_INJURED) return 0U;
    if (cargo_zone == CARGO_ZONE_MATERIAL) /* 判断：当前确认货物应送往的区域类型  等于  “当前货物属于材料区”；条件成立才执行对应语句或下一代码块。 */
        return target_is_material(type); /* 调用并返回结果：判断是否属于普通或核心物资。 */
    return (uint8_t)(target_is_material(type) || /* 向调用者返回物块类别或消息类型。 */
                     type == TASK_TARGET_INJURED); /* 继续组合条件：目标类别  等于  “橘色伤员”)；与前面的条件一起决定是否进入分支。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */


static void initialize_pose(void) /* 初始化地图位姿并记录俯仰、横滚基准；下面是函数实现。 */
{ /* 开始初始化地图位姿并记录俯仰、横滚基准的函数体。 */
    const gyroscope_data_t *gyro = Gyroscope_Get_Data(); /* 保存/定义陀螺仪最新姿态结构体的只读指针；初值来自 Gyroscope_Get_Data()。 */

    static const uint8_t red_start_map[4] = {
        RED_START_1_MAP_POSITION, RED_START_2_MAP_POSITION,
        RED_START_3_MAP_POSITION, RED_START_4_MAP_POSITION
    };
    uint8_t map_position = task.start_position;

    /* 红方按对称编号装载导航模板；后续按阵营读取独立推点参数。 */
    if (task.team == TASK_TEAM_RED)
        map_position = red_start_map[task.start_position - 1U];
    Navigation_Initialize_Pose(&pose, map_position); /* POS 为导航模板坐标。 */
    mission_start_x_mm = pose.x_mm;
    mission_start_y_mm = pose.y_mm;
    pitch_baseline_deg = gyro->pitch; /* 更新启动时俯仰基准，单位度；右侧计算为 俯仰角或待转换的俯仰原始值。 */
    Safety_Protection_Set_Attitude_Baseline(gyro->pitch, gyro->roll); /* 把任务启动姿态交给安全模块，作为倾倒判断基准。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void update_pose(void) /* 调用导航模块更新当前地图位姿；下面是函数实现。 */
{ /* 开始调用导航模块更新当前地图位姿的函数体。 */
    Navigation_Update_Pose(&pose); /* 用两轮平均增量和陀螺仪航向更新地图位置。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void begin_segment(void) /* 记录当前段运动的编码器起点与保持航向；下面是函数实现。 */
{ /* 开始记录当前段运动的编码器起点与保持航向的函数体。 */
    Navigation_Begin_Segment(&segment_left_start, &segment_right_start, /* 记录当前两轮累计计数及航向，作为本段运动起点。 */
                             &segment_yaw_deg, &pose); /* 继续上一行的参数或运算：本段定距行驶需要保持的航向；导航位姿，包含地图坐标、航向与里程计基准。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static float segment_distance_mm(void) /* 读取自本段起点以来两轮都完成的行程，单位毫米；下面是函数实现。 */
{
    return Navigation_Segment_Distance(segment_left_start,
                                       segment_right_start); /* 继续上一行的参数或运算：本段开始时右轮累计计数。 */
}

/* 每次切换先停车，再设置本阶段需要的舵机和计时。 */
static void change_state(task_state_t next_state, const char *reason)
{
    task_state_t previous_state = task.state;
    if (target_probe_phase != PROBE_IDLE)
        block_search_active = 0U; /* 中断探查后，新状态重发自己的搜索模式。 */
    target_probe_phase = PROBE_IDLE;
    task.state = next_state;
    state_started_tick = HAL_GetTick();
    command_sent = 0U;
    turn_stable_tick = 0U;
    last_approach_target_tick = 0U;
    last_valid_target_tick = state_started_tick;
    target_motion_blocked = 0U;
    target_no_target_frames = 0U;
    memset(&jump_target, 0, sizeof(jump_target));
    fine_edge_frames = 0U;
    Safety_Protection_Reset_Stall();
    Vision_Control_Reset_Stability();
    reset_vision_head_shake();
    reset_vision_progress();
    Motion_Control_Stop();
    if (next_state == TASK_CHECK_TARGET)
    {
        block_search_active = 0U; /* CHECK_GRAB 会结束物块搜索。 */
        zone_command_active = 0U; /* 新一轮抓取检查结束上一轮找区模式。 */
        grab_check_attempts = 0U;
        grab_result_pending = 0U;
        separate_restart_global = 0U;
        command_sent_tick = state_started_tick;
    }
    /* 丢失目标后保持原搜索方向，避免每次重获失败都左右反转形成摇头。 */

    switch (next_state)
    {
        case TASK_RECOVERY_BACK:
        case TASK_FINE_REALIGN_BACK:
        case TASK_EXIT_START:
        case TASK_FIRST_CENTER_DRIVE:
        case TASK_FIRST_SCATTER_BACK:
        case TASK_SEPARATE_BACK:
        case TASK_SEPARATE_RETURN:
        case TASK_PUSH_BEFORE_RELEASE:
        case TASK_PUSH_AFTER_RELEASE:
        case TASK_ESCAPE_SAFE_ZONE:
            begin_segment(); /* 记录实际朝向；退出沿此方向直退。 */
            break;
        case TASK_CAMERA_SEARCH:
            zone_command_active = 0U; /* 重新搜索物块，上一轮找区已结束。 */
            target_identity_locked = 0U;
            last_target_probe_tick = state_started_tick;
            block_search_active = 0U;
            memset(&probe_target, 0, sizeof(probe_target));
            fine_realign_attempts = 0U;
            task.selected_target = TASK_TARGET_NONE; /* 只有全局重选才换类别。 */
            PWM_Servo_Set_Pulse(SERVO_CAMERA_LIFT, CAMERA_SEARCH_US);
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_LIFT, GRIPPER_LIFT_WORK_US);
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_OPEN_US);
            memset(&target, 0, sizeof(target));
            memset(target_candidates, 0, sizeof(target_candidates));
            break;
        case TASK_ALIGN_PUSH_POINT:
            /* 回正只重开扫转，不重发已经启动的 FIND_ZONE。 */
            zone_loss_cycles = 0U;
            PWM_Servo_Set_Pulse(SERVO_CAMERA_LIFT, CAMERA_SEARCH_US);
            break;
        case TASK_FIND_ZONE:
            block_search_active = 0U;
            PWM_Servo_Set_Pulse(SERVO_CAMERA_LIFT, CAMERA_SEARCH_US);
            if (previous_state == TASK_ALIGN_PUSH_POINT || zone_command_active == 0U)
            {
                /* 每次回正后重新等待、左右扫转；与指令是否已发相互独立。 */
                zone_search_center_deg = pose.yaw_deg;
                zone_search_range_deg = VISION_ZONE_SEARCH_FIRST_DEG;
                zone_scan_direction = 1;
                zone_scan_sides = 0U;
                zone_last_seen_tick = state_started_tick;
            }
            command_sent = zone_command_active;
            zone_target.valid = zone_target.stable_frames = 0U;
            break;
        case TASK_CAMERA_RETRY_LOW:
            zone_command_active = 0U; /* 低位重抓切回物块搜索。 */
            target_identity_locked = 0U;
            PWM_Servo_Set_Pulse(SERVO_CAMERA_LIFT, CAMERA_VERIFY_US);
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_LIFT, GRIPPER_LIFT_WORK_US);
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_OPEN_US);
            target.valid = 0U;
            target.stable_frames = 0U;
            memset(target_candidates, 0, sizeof(target_candidates));
            Vision_Control_Reset_PID();
            break;
        case TASK_CAMERA_VERIFY:
            target_identity_locked = 0U;
            PWM_Servo_Set_Pulse(SERVO_CAMERA_LIFT, CAMERA_VERIFY_US);
            target.valid = 0U;
            target.stable_frames = 0U;
            memset(target_candidates, 0, sizeof(target_candidates));
            Vision_Control_Reset_PID();
            break;
        case TASK_FINE_APPROACH:
            /* 保留相机稳定后已经收到的低位目标，不重复清空。 */
            Vision_Control_Reset_PID();
            break;
        case TASK_CLOSE_GRIPPER:
        case TASK_SEPARATE_HIT:
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_CONTAIN_US);
            if (next_state == TASK_SEPARATE_HIT) begin_segment();
            break;
        case TASK_CAPTURE_BACK:
            PWM_Servo_Set_Pulse(SERVO_CAMERA_LIFT, CAMERA_SEARCH_US);
            begin_segment();
            break;
        case TASK_DRIVE_TO_PUSH_POINT:
            begin_segment();
            segment_yaw_deg = nav_target_yaw_deg;
            break;
        case TASK_REJECT_TARGET:
            separate_recovery_attempts = 0U;
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_OPEN_US);
            break;
        case TASK_SEPARATE_OPEN:
        case TASK_FIRST_SCATTER_OPEN:
        case TASK_RELEASE_TARGET:
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_OPEN_US);
            break;
        case TASK_LIFT_FOR_ESCAPE:
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_LIFT, GRIPPER_LIFT_ESCAPE_US);
            break;
        case TASK_STOPPED:
        case TASK_ERROR:
            block_search_active = zone_command_active = 0U;
            break;
        default:
            break;
    }
    Debug_Queue_Mission_State((uint8_t)previous_state, (uint8_t)next_state,
                             pose.x_mm, pose.y_mm, pose.yaw_deg,
                             nav_target_x_mm, nav_target_y_mm, nav_target_yaw_deg,
                             target.x, target.y,
                             absolute_float(Gyroscope_Get_Data()->pitch - pitch_baseline_deg),
                             reason);
    if (next_state == TASK_STOPPED) Debug_Queue_Mission_Stop();
}

static void set_state(task_state_t next_state) /* 调用统一状态切换入口；停止状态使用 STOP 原因；下面是函数实现。 */
{ /* 开始调用统一状态切换入口；停止状态使用 STOP 原因的函数体。 */
    /* 切换到“停止状态，每轮继续清零运动输出”；统一切换函数会先停车、重置状态计时并执行进入动作。 */
    change_state(next_state, next_state == TASK_STOPPED ? "STOP" : NULL);
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

uint8_t Task_Start_Mission(void) /* 检查视觉、陀螺仪和固定配置后进入出发状态；下面是函数实现。 */
{ /* 开始检查启动前提并记录基准，进入完整比赛的出发状态的函数体。 */
    if (task.state != TASK_WAIT_START || /* 判断：当前任务状态  不等于  “等待启动条件和启动命令”  或者；|| 表示满足其中一个条件即可。 */
        !team_selected || task.start_position < 1U || task.start_position > 4U || /* 还要求已经选定队伍，并且起点编号在 1～4 范围内。 */
        !task.vision_ready || !Gyroscope_Get_Data()->online)
        return 0U; /* 返回 0，表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。 */

    Other_Set_Start_Ready(0U); /* 已接受发车，退出准备状态。 */
    initialize_pose(); /* 初始化地图位姿并记录俯仰、横滚基准。 */
#if GRAB_ONLY_TEST_MODE
    return_to_search_point = 0U;
    set_state(TASK_CAMERA_SEARCH); /* 单项测试直接寻找首个绿色物块。 */
#else
    PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_CONTAIN_US);
    set_state(TASK_EXIT_START); /* 正式比赛先离开起点，再前往找寻点。 */
#endif
    return 1U; /* 返回 1，表示此检查成立/动作完成/已取得数据；由调用者进入对应后续流程。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Task_Stop(void) /* 切换到停止状态并请求视觉停止；下面是函数实现。 */
{ /* 开始切换到停止状态并请求视觉停止的函数体。 */
    set_state(TASK_STOPPED); /* 切换到“停止状态，每轮继续清零运动输出”；统一切换函数会先停车、重置状态计时并执行进入动作。 */
    (void)Vision_Receiver_Send_Stop(); /* 请求视觉板停止当前工作流程；此处显式忽略返回值，失败不会在本行处理。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void prepare_point_navigation(float x_mm, float y_mm, /* 保存目标点并计算指向它的航向，然后进入指定转向状态；下面是函数实现。 */
                                     task_state_t turn_state) /* 声明/传入turn_state。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    nav_target_x_mm = x_mm; /* 更新导航目标点地图 X 坐标，单位毫米；右侧计算为 地图横坐标。 */
    nav_target_y_mm = y_mm; /* 更新导航目标点地图 Y 坐标，单位毫米；右侧计算为 地图纵坐标。 */
    /* 更新当前导航或对正入口的目标航向，单位度；数据来源：用 atan2 计算当前位置指向目标地图点的航向。 */
    nav_target_yaw_deg = Navigation_Target_Yaw(&pose, x_mm, y_mm);
    set_state(turn_state); /* 调用统一状态切换入口；停止状态使用 STOP 原因。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t update_turn(float target_yaw_deg) /* 使用导航闭环转到目标航向并判断稳定完成；下面是函数实现。 */
{ /* 开始使用导航闭环转到目标航向并判断稳定完成的函数体。 */
    /* 两个推点转向状态使用更快轮速和更小角差。 */
    if (task.state == TASK_TURN_TO_PUSH_POINT || task.state == TASK_ALIGN_PUSH_POINT)
        return Navigation_Update_Push_Turn(target_yaw_deg, pose.yaw_deg, &turn_stable_tick);
    return Navigation_Update_Turn(target_yaw_deg, pose.yaw_deg, /* 调用并返回结果：根据航向误差原地转向，到容差内停车并等待稳定。 */
                                  &turn_stable_tick); /* 继续上一行的参数或运算：进入转角容差范围后的稳定计时起点。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void drive_with_heading(float speed, float target_yaw_deg) /* 按指定轮速与地图航向调用直行纠偏；下面是函数实现。 */
{ /* 开始按指定轮速与地图航向调用直行纠偏的函数体。 */
    Navigation_Drive_With_Heading(speed, target_yaw_deg, pose.yaw_deg); /* 用航向误差修正左右轮速度，保持给定方向行驶。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t update_distance_drive(float distance_mm, float speed, /* 用本段里程判断定距运动完成，否则继续保持航向行驶；下面是函数实现。 */
                                     float target_yaw_deg) /* 声明/传入期望地图航向，单位度。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    return Navigation_Update_Distance(distance_mm, segment_distance_mm(), speed, /* 调用并返回结果：走够指定路程则停车返回 1，否则继续按航向行驶。 */
                                      /*
                                       * 继续上一行的参数或运算：期望地图航向，单位度；导航位姿，
                                       * 包含地图坐标、航向与里程计基准；地图航向，单位度。
                                       */
                                      target_yaw_deg, pose.yaw_deg);
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* 出发使用固定 PWM 克服坡沿，陀螺仪纠偏，编码器判断走够距离。 */
static uint8_t update_start_exit(void)
{
    float correction;

    float yaw_rad = (pose.initial_yaw_deg + START_EXIT_YAW_OFFSET_DEG) *
                    0.017453292519943295f;
    /* 以任务起点累计前进行程，脱困后不会重复整段出发距离。 */
    float progress = (pose.x_mm - mission_start_x_mm) * cosf(yaw_rad) +
                     (pose.y_mm - mission_start_y_mm) * sinf(yaw_rad);

    if (progress >= START_EXIT_DISTANCE_MM)
    {
        Motion_Control_Stop();
        return 1U;
    }

    correction = Navigation_Angle_Error(
        pose.initial_yaw_deg + START_EXIT_YAW_OFFSET_DEG,
        pose.yaw_deg) * START_EXIT_YAW_KP_PWM;
    if (correction > START_EXIT_YAW_CORRECTION_LIMIT_PWM)
        correction = START_EXIT_YAW_CORRECTION_LIMIT_PWM;
    if (correction < -START_EXIT_YAW_CORRECTION_LIMIT_PWM)
        correction = -START_EXIT_YAW_CORRECTION_LIMIT_PWM;

    Motion_Control_Set_PWM((int16_t)(START_EXIT_PWM_PERCENT - correction),
                           (int16_t)(START_EXIT_PWM_PERCENT + correction));
    return 0U;
}

/* 撞散的定距动作：编码器判断距离，陀螺仪纠正航向。 */
static uint8_t update_separation_drive(float distance_mm, float speed_rpm,
                                       float target_yaw_deg)
{
    if (segment_distance_mm() >= distance_mm)
    {
        Motion_Control_Stop();
        return 1U;
    }
    Navigation_Drive_With_Heading_RPM(speed_rpm, target_yaw_deg, pose.yaw_deg);
    return 0U;
}

static uint8_t update_point_drive(void) /* 推进到地图目标点的导航动作；下面是函数实现。 */
{ /* 开始推进到地图目标点的导航动作的函数体。 */
    nav_target_yaw_deg = Navigation_Target_Yaw(&pose, nav_target_x_mm, nav_target_y_mm);
    return Navigation_Update_Point(&pose, nav_target_x_mm, nav_target_y_mm);
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */
static void set_search_point(void) /* 根据搜索点索引设置下一个地图搜索位置；下面是函数实现。 */
{ /* 开始根据搜索点索引设置下一个地图搜索位置的函数体。 */
    prepare_point_navigation(SEARCH_POINT_X_MM, SEARCH_POINT_Y_MM,
                             TASK_TURN_TO_SEARCH);
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t state_is_searching(task_state_t state)
{
    return (uint8_t)(state == TASK_CAMERA_SEARCH ||
                     state == TASK_CAMERA_RETRY_LOW ||
                     state == TASK_TURN_TO_SEARCH ||
                     state == TASK_DRIVE_TO_SEARCH ||
                     state == TASK_SEARCH_TARGET);
}

static uint8_t target_priority(task_target_t type)
{
    if (type == TASK_TARGET_INJURED) return TARGET_PRIORITY_INJURED;
    if (type == TASK_TARGET_CORE) return TARGET_PRIORITY_CORE;
    if (type == TASK_TARGET_NORMAL) return TARGET_PRIORITY_NORMAL;
    return 0U;
}

static uint8_t state_is_target_tracking(task_state_t state) /* 判断状态是否需要保留并跟踪已经选中的物块；下面是函数实现。 */
{ /* 开始判断状态是否需要保留并跟踪已经选中的物块的函数体。 */
    return (uint8_t)(state == TASK_COARSE_APPROACH || /* 向调用者返回状态值或调用者提供的状态快照地址；搜索视角下对准并粗接近物块。 */
                     /*
                      * 继续组合条件：状态值或调用者提供的状态快照地址  等于  “下降摄像头并等待新视角稳定”
                      *  或者；与前面的条件一起决定是否进入分支。
                      */
                     state == TASK_CAMERA_VERIFY ||
                     /*
                      * 继续组合条件：状态值或调用者提供的状态快照地址  等于  “近看视角下接近夹爪目标像素”)；
                      * 与前面的条件一起决定是否进入分支。
                      */
                     state == TASK_FINE_APPROACH);
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void update_candidate_observation(const vision_message_t *message, /* 按类别与像素距离关联最多三个候选观测，更新稳定次数和时间；下面是函数实现。 */
                                         task_target_t type, uint32_t now) /* 声明/传入物块类别或消息类型；当前上电毫秒数。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    uint8_t i; /* 保存/定义逐项处理数组/字节的循环下标。 */
    uint8_t slot = VISION_CANDIDATE_COUNT; /* 保存/定义候选观测准备写入的数组位置；初值来自 同时维护的候选槽位数。 */
    uint8_t oldest = 0U; /* 保存/定义候选列表中记录最旧的槽位；初值来自 0U。 */
    int32_t best_distance = 0x7FFFFFFF; /* 保存/定义已找到的最小候选坐标差；初值来自 0x7FFFFFFF。 */

    /*
     * 按索引遍历指定范围，每轮执行一次后面的循环体；逐项处理数组/字节的循环下标；同时维护的候选槽位数，
     * 不是允许抓取数量。
     */
    for (i = 0U; i < VISION_CANDIDATE_COUNT; ++i)
    { /* 开始此分支/循环/数据定义的代码块。 */
        int32_t dx; /* 保存/定义横向坐标差，单位随所在导航/视觉模块而定。 */
        int32_t dy; /* 保存/定义纵向坐标差，单位随所在导航/视觉模块而定。 */
        int32_t distance; /* 保存/定义坐标距离或候选差值，用于到点/关联判断。 */

        if (target_candidates[i].valid != 0U && /* 判断：候选物块数组[索引 i].有效标记  不等于  0U  并且；&& 要求相关条件同时成立。 */
            /*
             * 继续组合条件：当前时间/计数快照 - 候选物块数组[索引 i].本次记录的毫秒时间  大于  旧目标坐标
             * 可以继续保留的时间)；与前面的条件一起决定是否进入分支。
             */
            now - target_candidates[i].tick > VISION_TARGET_TIMEOUT_MS)
            target_candidates[i].valid = 0U; /* 清零当前数据是否满足使用条件，建立下一轮处理的初始状态。 */

        if (target_candidates[i].valid == 0U) /* 判断：候选物块数组[索引 i].有效标记  等于  0U；条件成立才执行对应语句或下一代码块。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            /*
             * 判断：候选槽位  等于  同时维护的候选槽位数；成立时：更新候选观测准备写入的数组位置；
             * 右侧计算为 索引 i。
             */
            if (slot == VISION_CANDIDATE_COUNT) slot = i;
            continue; /* 跳过本次循环剩余处理，继续检查下一个元素。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        /*
         * 判断：候选物块数组[索引 i].本次记录的毫秒时间  小于  候选物块数组[候选列表中记录最旧的槽位].本次
         * 记录的毫秒时间；条件成立才执行对应语句或下一代码块。
         */
        if (target_candidates[i].tick < target_candidates[oldest].tick)
            oldest = i; /* 更新候选列表中记录最旧的槽位；右侧计算为 索引 i。 */
        /*
         * 判断：候选物块数组[索引 i].目标类别  不等于  目标类别；成立时：跳过本次循环剩余处理，
         * 继续检查下一个元素。
         */
        if (target_candidates[i].type != type) continue;

        /*
         * 更新横向坐标差，单位随所在导航/视觉模块而定；右侧计算为 新观测横坐标 - 候选物块数组[索引 i].目标
         * 图像横坐标。
         */
        dx = message->x - target_candidates[i].x;
        /*
         * 更新纵向坐标差，单位随所在导航/视觉模块而定；右侧计算为 新观测纵坐标 - 候选物块数组[索引 i].目标
         * 图像纵坐标。
         */
        dy = message->y - target_candidates[i].y;
        /*
         * 判断：取绝对值(横向坐标差)  大于  搜索候选坐标关联允许的单轴变化  或者；
         * || 表示满足其中一个条件即可。
         */
        if (absolute_int32(dx) > VISION_SEARCH_STABLE_DELTA_PX ||
            absolute_int32(dy) > VISION_SEARCH_STABLE_DELTA_PX) /* 取得 32 位计数差的绝对值，用于距离或像素差比较。 */
            continue; /* 跳过本次循环剩余处理，继续检查下一个元素。 */

        /*
         * 更新坐标距离或候选差值，用于到点/关联判断；数据来源：取得 32 位计数差的绝对值，
         * 用于距离或像素差比较。
         */
        distance = absolute_int32(dx) + absolute_int32(dy);
        if (distance < best_distance) /* 判断：距离  小于  已找到的最小候选坐标差；条件成立才执行对应语句或下一代码块。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            best_distance = distance; /* 更新已找到的最小候选坐标差；右侧计算为 距离。 */
            slot = i; /* 更新候选观测准备写入的数组位置；右侧计算为 索引 i。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    /*
     * 判断：候选槽位  等于  同时维护的候选槽位数；成立时：更新候选观测准备写入的数组位置；
     * 右侧计算为 候选列表中记录最旧的槽位。
     */
    if (slot == VISION_CANDIDATE_COUNT) slot = oldest;
    if (target_candidates[slot].valid == 0U || /* 判断：候选物块数组[候选槽位].有效标记  等于  0U  或者；|| 表示满足其中一个条件即可。 */
        target_candidates[slot].type != type || /* 继续组合条件：候选物块数组[候选槽位].目标类别  不等于  目标类别  或者；与前面的条件一起决定是否进入分支。 */
        best_distance == 0x7FFFFFFF) /* 继续组合条件：已找到的最小候选坐标差  等于  0x7FFFFFFF)；与前面的条件一起决定是否进入分支。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        target_candidates[slot].stable_frames = 1U; /* 将连续稳定观测/调用次数，具体计数来源见更新函数设为 1，表示已成立/已准备。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    else if (target_candidates[slot].stable_frames < 255U) /* 判断：候选物块数组[候选槽位].连续到位次数  小于  255U；条件成立才执行对应语句或下一代码块。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        ++target_candidates[slot].stable_frames; /* 递增候选物块数组，按类别与坐标关联，不含独立物块 ID，供下一次处理使用。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    target_candidates[slot].type = type; /* 把传入/已有值写入物块类别或消息类型，供后续更新使用。 */
    target_candidates[slot].x = message->x; /* 更新目标图像横坐标，单位像素；右侧计算为 新观测横坐标。 */
    target_candidates[slot].y = message->y; /* 更新目标图像纵坐标，单位像素；右侧计算为 新观测纵坐标。 */
    target_candidates[slot].tick = now; /* 更新本次记录的毫秒时间；右侧计算为 当前时间/计数快照。 */
    target_candidates[slot].valid = 1U; /* 将当前数据是否满足使用条件设为 1，表示已成立/已准备。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void select_best_candidate(uint32_t now) /* 只比较稳定候选：全局按优先级和远近，低位按夹爪位置。 */
{ /* 开始搜索时优先图像 y 较大的候选；近看重选时优先靠近夹爪期望像素的同类候选的函数体。 */
    uint8_t i; /* 保存/定义逐项处理数组/字节的循环下标。 */
    uint8_t best = VISION_CANDIDATE_COUNT; /* 保存/定义当前最优候选的数组下标；初值来自 同时维护的候选槽位数。 */
    int32_t best_score = 0x7FFFFFFF; /* 保存/定义当前最优候选的排序分数；初值来自 0x7FFFFFFF。 */

    /*
     * 按索引遍历指定范围，每轮执行一次后面的循环体；逐项处理数组/字节的循环下标；同时维护的候选槽位数，
     * 不是允许抓取数量。
     */
    for (i = 0U; i < VISION_CANDIDATE_COUNT; ++i)
    { /* 开始此分支/循环/数据定义的代码块。 */
        int32_t score; /* 保存/定义候选排序分数，越小越优先。 */
        target_observation_t *candidate = &target_candidates[i]; /* 保存/定义正在比较的候选观测；初值来自 &候选物块数组[索引 i]。 */

        if (candidate->valid == 0U || /* 判断：当前数据是否满足使用条件  等于  0U  或者；|| 表示满足其中一个条件即可。 */
            /*
             * 继续组合条件：当前时间/计数快照 - 本次记录的毫秒时间  大于  旧目标坐标可以继续保留的时间  或
             * 者；与前面的条件一起决定是否进入分支。
             */
            now - candidate->tick > VISION_TARGET_TIMEOUT_MS ||
            target_is_allowed(candidate->type) == 0U ||
            candidate->stable_frames < VISION_TARGET_STABLE_FRAMES) /* 依据首趟绿色和载货类型规则筛除当前不允许追踪的类别。 */
            continue; /* 跳过本次循环剩余处理，继续检查下一个元素。 */
        if (task.selected_target != TASK_TARGET_NONE &&
            candidate->type != task.selected_target) /* 继续组合条件：物块类别或消息类型  不等于  当前锁定的物块类别)；与前面的条件一起决定是否进入分支。 */
            continue; /* 跳过本次循环剩余处理，继续检查下一个元素。 */

        if (state_is_searching(task.state))
        { /* 开始此分支/循环/数据定义的代码块。 */
            /* 先按价值排序，同价值时图像 y 越大越近。 */
            score = -(int32_t)target_priority(candidate->type) * 10000 -
                    candidate->y;
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        else /* 前一个 if 条件不成立时执行下面的处理。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            /* 识别视角选择最接近抓夹目标位置的物块。 */
            /* 更新候选排序分数，越小越优先；数据来源：取得 32 位计数差的绝对值，用于距离或像素差比较。 */
            score = absolute_int32(candidate->x - (int32_t)VISION_GRAB_TARGET_X) +
                    absolute_int32(candidate->y - (int32_t)VISION_GRAB_TARGET_Y); /* 取得 32 位计数差的绝对值，用于距离或像素差比较。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

        /*
         * 判断：最优候选下标  等于  同时维护的候选槽位数  或者  候选排序分数  小于  当前最优候选的排序分数；
         * || 表示满足其中一个条件即可。
         */
        if (best == VISION_CANDIDATE_COUNT || score < best_score)
        { /* 开始此分支/循环/数据定义的代码块。 */
            best = i; /* 更新当前最优候选的数组下标；右侧计算为 索引 i。 */
            best_score = score; /* 更新当前最优候选的排序分数；右侧计算为 候选排序分数。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */

    if (best != VISION_CANDIDATE_COUNT) /* 判断：最优候选下标  不等于  同时维护的候选槽位数；条件成立才执行对应语句或下一代码块。 */
        target = target_candidates[best]; /* 复制选中的候选作为当前目标；没有独立物块 ID，身份依靠类别和坐标近邻关联。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

/* 探查坐标独立保存；模式切换等待内的残留帧直接忽略。 */
static void update_probe_observation(const vision_message_t *message, uint32_t now)
{
    task_target_t type = parse_target_type(message->text);
    if (target_probe_phase != PROBE_SCANNING || type != probe_type ||
        now - target_probe_tick < VISION_MODE_SETTLE_MS ||
        now - target_probe_tick >= VISION_TARGET_PROBE_WINDOW_MS ||
        target_is_allowed(type) == 0U) return;
    if (probe_target.valid != 0U &&
        now - probe_target.tick <= VISION_TARGET_TIMEOUT_MS &&
        absolute_int32(message->x - probe_target.x) <= VISION_SEARCH_STABLE_DELTA_PX &&
        absolute_int32(message->y - probe_target.y) <= VISION_SEARCH_STABLE_DELTA_PX)
    {
        if (probe_target.stable_frames < 255U) ++probe_target.stable_frames;
    }
    else
        probe_target.stable_frames = 1U;
    probe_target.type = type;
    probe_target.x = message->x;
    probe_target.y = message->y;
    probe_target.tick = now;
    probe_target.valid = 1U;
}

static void update_target_observation(const vision_message_t *message)
{
    task_target_t type = parse_target_type(message->text);
    uint32_t now = HAL_GetTick();
    int32_t dx, dy;
    if (target_probe_phase != PROBE_IDLE)
    {
        update_probe_observation(message, now);
        return;
    }
    if (target_is_allowed(type) == 0U) return;
    if (task.selected_target != TASK_TARGET_NONE && type != task.selected_target) return;
    if ((state_is_searching(task.state) || state_is_target_tracking(task.state)) &&
        (command_sent == 0U || now - command_sent_tick < VISION_MODE_SETTLE_MS)) return;
    if (task.state == TASK_CAMERA_VERIFY &&
        now - state_started_tick < CAMERA_SERVO_SETTLE_MS) return;
    if (search_after_safe_turn != 0U) return;
    if (target_identity_locked == 0U &&
        (state_is_searching(task.state) || state_is_target_tracking(task.state)))
    {
        update_candidate_observation(message, type, now);
        select_best_candidate(now);
        if (target.stable_frames >= VISION_TARGET_STABLE_FRAMES)
        {
            target_no_target_frames = 0U;
            target_motion_blocked = 0U;
            if (task.selected_target != TASK_TARGET_NONE) target_identity_locked = 1U;
        }
        return;
    }
    if (state_is_target_tracking(task.state) == 0U &&
        task.state != TASK_CAMERA_RETRY_LOW) return;
    dx = message->x - target.x;
    dy = message->y - target.y;
    if (absolute_int32(dx) > VISION_TRACK_MAX_JUMP_PX ||
        absolute_int32(dy) > VISION_TRACK_MAX_JUMP_PX)
    {
        /* 视觉在多个同类物块间切换时，先要求新坐标连续稳定两帧，再接管旧目标。 */
        if (jump_target.valid != 0U && jump_target.type == type &&
            now - jump_target.tick <= VISION_TARGET_TIMEOUT_MS &&
            absolute_int32(message->x - jump_target.x) <= VISION_TARGET_STABLE_DELTA_PX &&
            absolute_int32(message->y - jump_target.y) <= VISION_TARGET_STABLE_DELTA_PX)
        {
            if (jump_target.stable_frames < 255U) ++jump_target.stable_frames;
        }
        else
        {
            jump_target.stable_frames = 1U;
        }
        jump_target.type = type;
        jump_target.x = message->x;
        jump_target.y = message->y;
        jump_target.tick = now;
        jump_target.valid = 1U;

        if (jump_target.stable_frames >= VISION_TARGET_STABLE_FRAMES)
        {
            target = jump_target; /* 同类别坐标重获，不消耗高价值目标切换机会。 */
            memset(&jump_target, 0, sizeof(jump_target));
            target_no_target_frames = 0U;
            target_motion_blocked = 0U;
            last_valid_target_tick = target.tick;
            last_approach_target_tick = 0U;
            Vision_Control_Reset_PID();
        }
        return;
    }
    memset(&jump_target, 0, sizeof(jump_target)); /* 原目标重新出现，放弃未确认的跳变。 */
    if (target.valid != 0U && target.type == type &&
        absolute_int32(dx) <= VISION_TARGET_STABLE_DELTA_PX &&
        absolute_int32(dy) <= VISION_TARGET_STABLE_DELTA_PX)
    {
        if (target.stable_frames < 255U) ++target.stable_frames;
    }
    else
        target.stable_frames = 1U;
    target.type = type;
    target.x = message->x;
    target.y = message->y;
    target.tick = now;
    target.valid = 1U;
    target_no_target_frames = 0U;
    target_motion_blocked = 0U;
}

static void update_zone_observation(const vision_message_t *message)
{
    uint32_t now = HAL_GetTick();
    const char *expected_label = task.team == TASK_TEAM_RED ? "red_zone" : "blue_zone";

    /* 只在本轮 FIND_ZONE 流程中接收己方分区，防止旧消息干扰抓取。 */
    if ((task.state != TASK_FIND_ZONE && task.state != TASK_ALIGN_ZONE) ||
        strcmp(message->text, expected_label) != 0)
        return;
    if (task.state == TASK_FIND_ZONE && command_sent == 0U) return;

    if (zone_target.valid != 0U &&
        now - zone_target.tick <= VISION_TARGET_TIMEOUT_MS &&
        absolute_int32(message->x - zone_target.x) <= VISION_ZONE_STABLE_DELTA_PX &&
        absolute_int32(message->y - zone_target.y) <= VISION_ZONE_STABLE_DELTA_PX)
    {
        if (zone_target.stable_frames < 255U) ++zone_target.stable_frames;
    }
    else
    {
        zone_target.stable_frames = 1U;
    }

    zone_target.x = message->x;
    zone_target.y = message->y;
    zone_target.tick = now;
    zone_target.valid = 1U;
    if (zone_target.stable_frames >= VISION_TARGET_STABLE_FRAMES)
        zone_last_seen_tick = now;
}

static uint8_t zone_target_is_fresh(void)
{
    return (uint8_t)(zone_target.valid != 0U &&
                     HAL_GetTick() - zone_target.tick <= VISION_TARGET_TIMEOUT_MS);
}
/* 围绕入口按配置角度左右扫转；返回1表示完整扫完一轮。 */
static uint8_t update_zone_search(void)
{
    float offset = Navigation_Angle_Error(pose.yaw_deg, zone_search_center_deg);
    float speed;
    uint8_t completed_cycle = 0U;

    if (HAL_GetTick() - zone_last_seen_tick < VISION_ZONE_SEARCH_DELAY_MS)
    {
        Motion_Control_Stop();
        return 0U;
    }
    if ((float)zone_scan_direction * offset >=
        zone_search_range_deg - VISION_ZONE_SEARCH_TOLERANCE_DEG)
    {
        zone_scan_direction = (int8_t)-zone_scan_direction;
        if (zone_scan_sides < 2U) ++zone_scan_sides;
        if (zone_scan_sides >= 2U)
        {
            zone_scan_sides = 0U;
            completed_cycle = 1U;
        }
    }
    speed = (float)zone_scan_direction * VISION_ZONE_SEARCH_SPEED_RPM;
    Motion_Control_Set_RPM(-speed, speed);
    return completed_cycle;
}

static void service_vision(void) /* 取完待处理视觉消息，转发日志并更新握手、目标和抓取结果；下面是函数实现。 */
{ /* 开始取完待处理视觉消息，转发日志并更新握手、目标和抓取结果的函数体。 */
    vision_message_t message; /* 保存/定义解析后的视觉消息或待发送文本。 */

    while (Vision_Receiver_Poll(&message)) /* 只要本行条件成立就继续循环；解析后的视觉消息或待发送文本。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        Debug_Queue_Vision_Line(message.raw); /* 将一条视觉原文排入调试转发队列并记录最后一条。 */

        /*
         * 判断：视觉消息类型  等于  “视觉队伍设置已确认”  并且  本轮是否已经成功发送队伍指令  并且；
         * && 要求相关条件同时成立。
         */
        if (message.type == VISION_MSG_READY && team_sent &&
            strcmp(message.text, /* 比较两个字符串；返回 0 才表示内容相等。 */
                   /*
                    * 继续上一行的参数或运算：任务上下文，保存状态、队伍、物块类别和载货信息；红蓝队伍枚举；
                    * 红队。
                    */
                   task.team == TASK_TEAM_RED ? "RED" : "BLUE") == 0)
        { /* 开始此分支/循环/数据定义的代码块。 */
            task.vision_ready = 1U; /* 将是否收到与当前队伍匹配的 READY 确认设为 1，表示已成立/已准备。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        else if (message.type == VISION_MSG_TARGET &&
                 message.kind == VISION_KIND_BLOCK) /* 继续组合条件：视觉目标种类  等于  “物块目标”)；与前面的条件一起决定是否进入分支。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            update_target_observation(&message); /* 按当前状态筛选视觉目标，关联候选或更新已锁定目标。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        else if (message.type == VISION_MSG_TARGET &&
                 message.kind == VISION_KIND_ZONE)
        {
            update_zone_observation(&message);
        }
        else if (message.type == VISION_MSG_NO_TARGET &&
                 message.kind == VISION_KIND_ZONE)
        {
            /* 单帧漏检不清空安全区坐标，最多沿用 VISION_CONTROL_HOLD_MS。 */
        }
        else if (message.type == VISION_MSG_NO_TARGET && /* 判断：视觉消息类型  等于  “视觉本次未检测到目标”  并且；&& 要求相关条件同时成立。 */
                 message.kind == VISION_KIND_BLOCK) /* 继续组合条件：视觉目标种类  等于  “物块目标”)；与前面的条件一起决定是否进入分支。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            if (target_probe_phase != PROBE_IDLE)
            {
                if (target_probe_phase == PROBE_SCANNING &&
                    HAL_GetTick() - target_probe_tick >= VISION_MODE_SETTLE_MS)
                    probe_target.valid = probe_target.stable_frames = 0U;
                continue; /* 探查 NO_TARGET 不清原目标，也不改变其失联时间。 */
            }
            if ((state_is_searching(task.state) || state_is_target_tracking(task.state)) &&
                (command_sent == 0U ||
                 HAL_GetTick() - command_sent_tick < VISION_MODE_SETTLE_MS)) continue;
            if (state_is_target_tracking(task.state) != 0U)
            {
                if (target_no_target_frames < 255U) ++target_no_target_frames;
                if (target_no_target_frames >= VISION_NO_TARGET_STOP_FRAMES &&
                    target_motion_blocked == 0U &&
                    HAL_GetTick() - last_valid_target_tick >=
                        VISION_TARGET_LOST_CONTINUE_MS)
                {
                    target_motion_blocked = 1U;
                    target.valid = 0U;
                    target.stable_frames = 0U;
                    last_approach_target_tick = 0U;
                    memset(&jump_target, 0, sizeof(jump_target));
                    memset(target_candidates, 0, sizeof(target_candidates));
                    /* 连续丢失后，新坐标仍须稳定两帧才接管。 */
                    Vision_Control_Reset_Stability();
                    Motion_Control_Stop();
                }
            }
            /* 单帧漏检继续沿用短时间旧坐标，连续漏检才停车。 */
            if (state_is_searching(task.state) == 0U &&
                state_is_target_tracking(task.state) == 0U) /* 判断状态是否需要保留并跟踪已经选中的物块。 */
            { /* 开始此分支/循环/数据定义的代码块。 */
                target.valid = 0U; /* 清零当前数据是否满足使用条件，建立下一轮处理的初始状态。 */
                target.stable_frames = 0U; /* 清零连续稳定观测/调用次数，具体计数来源见更新函数，建立下一轮处理的初始状态。 */
            } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        else if (message.type == VISION_MSG_GRAB_RESULT) /* 判断：视觉消息类型  等于  “视觉抓取检查结果”；条件成立才执行对应语句或下一代码块。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            /* 只接受本轮 CHECK_GRAB 发出后到达的结果，其他延迟结果只保留在视觉日志中。 */
            if (task.state == TASK_CHECK_TARGET && command_sent != 0U)
            {
                grab_result = message.grab_result;
                grab_count = message.count;
                grab_normal_count = message.normal_count;
                grab_core_count = message.core_count;
                grab_injured_count = message.injured_count;
                grab_danger_count = message.danger_count;
                grab_result_pending = 1U;
            }
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        else if (message.type == VISION_MSG_ERROR) /* 判断：视觉消息类型  等于  “视觉端报告的错误”；条件成立才执行对应语句或下一代码块。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            block_search_active = 0U;
            target_probe_phase = PROBE_IDLE;
            if (task.state == TASK_WAIT_START)
            {
                task.vision_ready = 0U;
                team_sent = 0U;
                vision_reset_pending = 1U;
                last_team_tx_tick = HAL_GetTick() - VISION_TEAM_RETRY_MS;
            }
            else if (task.state != TASK_STOPPED && task.state != TASK_ERROR &&
                     state_is_recovering(task.state) == 0U && task.state != TASK_WAIT_SENSOR)
            {
                /* 包括 valid_grab_required：指令被拒绝不能视为找区成功，沿用脱困流程。 */
                if (task.state == TASK_FIND_ZONE || task.state == TASK_ALIGN_ZONE)
                    zone_command_active = 0U;
                start_recovery(task.state, "VISION_ERROR");
            }
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static void update_team_handshake(void) /* 按需要先重置视觉，再周期重发队伍设置直到 READY；下面是函数实现。 */
{ /* 开始按需要先重置视觉，再周期重发队伍设置直到 READY的函数体。 */
    /*
     * 判断：当前任务状态  等于  “停止状态，每轮继续清零运动输出”  或者  当前任务状态  等于  “故障状态，
     * 每轮继续清零运动输出”；成立时：结束本次函数调用，返回上一层；不会停止其他模块的主循环更新；
     * || 表示满足其中一个条件即可。
     */
    if (task.state == TASK_STOPPED || task.state == TASK_ERROR) return;
    if (vision_reset_pending) /* 判断：是否需要先发送视觉重置指令；条件成立才执行对应语句或下一代码块。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        if (Vision_Receiver_Send_Reset() == HAL_OK) /* 判断：Vision_Receiver_Send_Reset()  等于  HAL 成功状态；条件成立才执行对应语句或下一代码块。 */
        { /* 开始此分支/循环/数据定义的代码块。 */
            block_search_active = zone_command_active = 0U;
            vision_reset_pending = 0U; /* 清零是否需要先发送视觉重置指令，建立下一轮处理的初始状态。 */
            last_team_tx_tick = HAL_GetTick(); /* 更新最近一次队伍/重置指令发送时间；数据来源：读取上电以来的毫秒计数。 */
        } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
        return; /* 结束本次函数调用，返回上一层；不会停止其他模块的主循环更新。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
    /*
     * 判断：是否收到与当前队伍匹配的 READY 确认  不等于  0U；成立时：结束本次函数调用，返回上一层；
     * 不会停止其他模块的主循环更新。
     */
    if (team_selected == 0U || task.vision_ready != 0U) return;

    /*
     * 判断：当前毫秒数() - 最近一次队伍/重置指令发送时间  大于或等于  视觉未确认队伍时的重发间隔  并且；
     * 用当前毫秒数减记录时间判断是否到期，不阻塞等待；&& 要求相关条件同时成立。
     */
    if (HAL_GetTick() - last_team_tx_tick >= VISION_TEAM_RETRY_MS &&
        Vision_Receiver_Send_Team((uint8_t)(task.team == TASK_TEAM_RED)) == HAL_OK) /* 向视觉板发送红队或蓝队设置。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        block_search_active = zone_command_active = 0U;
        team_sent = 1U; /* 将本轮是否已经成功发送队伍指令设为 1，表示已成立/已准备。 */
        last_team_tx_tick = HAL_GetTick(); /* 更新最近一次队伍/重置指令发送时间；数据来源：读取上电以来的毫秒计数。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t target_is_fresh(void) /* 判断目标有效且最后观测距今未超过允许时间；下面是函数实现。 */
{ /* 开始判断目标有效且最后观测距今未超过允许时间的函数体。 */
    return (uint8_t)(target.valid != 0U && /* 返回 0，表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。 */
                     HAL_GetTick() - target.tick <= VISION_TARGET_TIMEOUT_MS); /* 读取上电以来的毫秒计数。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static uint8_t try_lock_visible_target(task_state_t next_state)
{
    if (target_is_fresh() &&
        target.stable_frames >= VISION_TARGET_STABLE_FRAMES &&
        target_is_allowed(target.type))
    {
        task.selected_target = target.type;
        target_identity_locked = 1U;
        if (next_state == TASK_COARSE_APPROACH) last_target_probe_tick = HAL_GetTick();
        Vision_Control_Reset_PID();
        set_state(next_state);
        send_block_search_once(task.selected_target);
        return 1U;
    }
    return 0U;
}

/* 短时丢失只慢转找原类别，持续丢失才返回 -1 重新搜索。 */
/* 只在高位粗接近探查：绿色轮流查橙/黑，黑色只查橙色。 */
static void update_target_probe(uint32_t now)
{
    if (target_probe_phase == PROBE_SCANNING)
    {
        if (probe_target.valid != 0U &&
            probe_target.stable_frames >= VISION_TARGET_STABLE_FRAMES &&
            now - probe_target.tick <= VISION_TARGET_TIMEOUT_MS &&
            now - target_probe_tick < VISION_TARGET_PROBE_WINDOW_MS &&
            target_priority(probe_target.type) > target_priority(task.selected_target))
        {
            Debug_Queue_Mission_Target("SWITCH", (uint8_t)task.selected_target,
                                       (uint8_t)probe_target.type);
            task.selected_target = probe_target.type;
            target_switch_used = 1U; /* 只有实际切换成功，才消耗本轮唯一切换机会。 */
            target = probe_target;
            memset(&jump_target, 0, sizeof(jump_target));
            target_identity_locked = 1U;
            target_probe_phase = PROBE_IDLE;
            target_motion_blocked = target_no_target_frames = 0U;
            last_valid_target_tick = target.tick;
            last_approach_target_tick = 0U;
            command_sent_tick = block_search_tick;
            Vision_Control_Reset_PID();
            return;
        }
        if (now - target_probe_tick < VISION_TARGET_PROBE_WINDOW_MS) return;
        target_probe_phase = PROBE_RESTORE;
    }
    if (target_probe_phase == PROBE_RESTORE)
    {
        if (send_block_search(task.selected_target) != HAL_OK) return;
        block_search_active = 1U;
        block_search_type = task.selected_target;
        block_search_tick = command_sent_tick = now;
        command_sent = 1U;
        target_probe_phase = PROBE_SETTLING;
        Debug_Queue_Mission_Target("RESTORE", (uint8_t)probe_type,
                                   (uint8_t)task.selected_target);
        return;
    }
    if (target_probe_phase == PROBE_SETTLING)
    {
        if (now - block_search_tick >= VISION_MODE_SETTLE_MS)
        {
            target_probe_phase = PROBE_IDLE;
            last_target_probe_tick = now;
        }
        return;
    }
    if (task.state != TASK_COARSE_APPROACH || task.first_green_delivered == 0U ||
        target_switch_used != 0U || target.valid == 0U || target_motion_blocked != 0U ||
        now - target.tick > VISION_BLOCK_CONTROL_HOLD_MS ||
        now - last_target_probe_tick < VISION_TARGET_PROBE_INTERVAL_MS ||
        target.y >= (int32_t)VISION_COARSE_STOP_Y) return;
    if (task.selected_target == TASK_TARGET_NORMAL ||
        task.selected_target == TASK_TARGET_CORE)
        probe_type = TASK_TARGET_INJURED; /* 本次机会优先探查价值最高的伤员。 */
    else
        return;
    if (target_is_allowed(probe_type) == 0U)
    {
        probe_type = TASK_TARGET_CORE; /* 已载材料时不混抓伤员。 */
        if (target_is_allowed(probe_type) == 0U ||
            target_priority(probe_type) <= target_priority(task.selected_target)) return;
    }
    if (send_block_search(probe_type) != HAL_OK) return;

    block_search_active = 1U;
    block_search_type = probe_type;
    block_search_tick = target_probe_tick = now;
    target_probe_phase = PROBE_SCANNING;
    memset(&probe_target, 0, sizeof(probe_target));
    Debug_Queue_Mission_Target("PROBE", (uint8_t)task.selected_target, (uint8_t)probe_type);
}

static int8_t update_visual_approach(float target_x,
                                     float max_forward_speed,
                                     float min_forward_speed, float stop_y,
                                     float x_tolerance, float forward_x_limit)
{
    uint32_t now = HAL_GetTick();
    uint8_t valid;
    int8_t result;
    send_block_search_once(task.selected_target);
    if (task.state == TASK_COARSE_APPROACH && command_sent != 0U) update_target_probe(now);
    if (command_sent == 0U ||
        (target_probe_phase == PROBE_IDLE && now - command_sent_tick < VISION_MODE_SETTLE_MS))
    {
        Motion_Control_Stop();
        return 0;
    }
    valid = (uint8_t)(target_is_fresh() && target_motion_blocked == 0U &&
                      now - target.tick <= VISION_BLOCK_CONTROL_HOLD_MS &&
                      target.type == task.selected_target && target_is_allowed(target.type));
    if (valid == 0U)
    {
        Vision_Control_Reset_Stability();
        fine_edge_frames = 0U;
        if (now - last_valid_target_tick < VISION_TARGET_LOST_CONTINUE_MS)
            return 0; /* 一秒宽限内保持上一条电机指令，避免短暂漏检时停车。 */
        if (now - last_valid_target_tick >= VISION_REACQUIRE_TIMEOUT_MS)
        {
            Motion_Control_Stop();
            return -1;
        }
        if (now - last_valid_target_tick >= VISION_TARGET_TIMEOUT_MS)
        {
            float speed = target.x < (int32_t)target_x ?
                          -VISION_FINE_REACQUIRE_SPEED_RPM : VISION_FINE_REACQUIRE_SPEED_RPM;
            Motion_Control_Set_RPM(speed, -speed);
        }
        else
            Motion_Control_Stop();
        return 0;
    }
    last_valid_target_tick = target.tick;
    if (target.tick == last_approach_target_tick) return 0;
    last_approach_target_tick = target.tick;
    if (target_probe_phase == PROBE_IDLE &&
        update_vision_head_shake(now, target_x - (float)target.x, x_tolerance))
    {
        Motion_Control_Stop();
        return -3; /* 连续左右摇头超时，交给状态机执行一次撞散。 */
    }
    if (target_probe_phase == PROBE_IDLE &&
        update_vision_progress(now, target.y) != 0U)
    {
        Motion_Control_Stop();
        return -4; /* 目标长时间没有靠近，交给状态机执行一次撞散。 */
    }
    if (task.state == TASK_FINE_APPROACH)
    {
        if (target.y >= VISION_FINE_REALIGN_TRIGGER_Y &&
            absolute_float(target_x - (float)target.x) > forward_x_limit)
        {
            if (fine_edge_frames < VISION_FINE_REALIGN_STABLE_FRAMES) ++fine_edge_frames;
            if (fine_edge_frames >= VISION_FINE_REALIGN_STABLE_FRAMES)
            {
                Motion_Control_Stop();
                return -2; /* 低位过近但横向未对准，先短退扩大视野。 */
            }
        }
        else
            fine_edge_frames = 0U;
    }
    result = Vision_Control_Update(valid, target.x, target.y, target_x,
                                   max_forward_speed, min_forward_speed, stop_y,
                                   x_tolerance, forward_x_limit);
    if (result > 0 && target_probe_phase != PROBE_IDLE)
    {
        if (target_probe_phase == PROBE_SCANNING) target_probe_phase = PROBE_RESTORE;
        update_target_probe(now); /* 降相机前先恢复所选类别。 */
        return 0;
    }
    return result;
}

static float distance_to_navigation_target(void)
{
    float dx = nav_target_x_mm - pose.x_mm;
    float dy = nav_target_y_mm - pose.y_mm;
    return sqrtf(dx * dx + dy * dy);
}

/* 前往推点时按剩余距离减速，远处保持高速，接近后给航向修正留出时间。 */
static float push_point_drive_speed(void)
{
    float distance = distance_to_navigation_target();
    if (distance <= NAV_DRIVE_SLOW_DISTANCE_MM) return NAV_DRIVE_SLOW_SPEED_COUNTS;
    if (distance <= NAV_DRIVE_MEDIUM_DISTANCE_MM) return NAV_DRIVE_MEDIUM_SPEED_COUNTS;
    return NAV_DRIVE_SPEED_COUNTS;
}

/* 按阵营和货物读取各自的推点参数；坐标遵循起点所用的导航模板。 */
static void select_push_point(void)
{
    if (task.team == TASK_TEAM_RED)
    {
        nav_target_x_mm = cargo_zone == CARGO_ZONE_INJURED ?
                          PUSH_POINT_RED_INJURED_X_MM : PUSH_POINT_RED_MATERIAL_X_MM;
        nav_target_y_mm = PUSH_POINT_RED_Y_MM;
    }
    else
    {
        nav_target_x_mm = cargo_zone == CARGO_ZONE_INJURED ?
                          PUSH_POINT_BLUE_INJURED_X_MM : PUSH_POINT_BLUE_MATERIAL_X_MM;
        nav_target_y_mm = PUSH_POINT_BLUE_Y_MM;
    }
    nav_target_yaw_deg = Navigation_Target_Yaw(&pose, nav_target_x_mm, nav_target_y_mm);
}

static void start_return_to_push_point(void)
{
    select_push_point();
    set_state(TASK_TURN_TO_PUSH_POINT);
}

static uint8_t push_start_needs_retry(void)
{
    /* 已由安全区画面完成对准，不再用累计位姿重复否决。 */
    return 0U;
}

/* 未对准、丢失或找不到安全区时，回正入口后重新找区。 */
static void start_push_point_retry(const char *reason)
{
    /* 保留本轮找区指令，视觉持续回传；回正后只重置扫转进度。 */
    zone_target.valid = 0U;
    zone_target.stable_frames = 0U;
    nav_target_yaw_deg = task.team == TASK_TEAM_RED ?
                         PUSH_POINT_RED_YAW_DEG : PUSH_POINT_BLUE_YAW_DEG;
    change_state(TASK_ALIGN_PUSH_POINT, reason);
}

static void start_safe_push(float push_yaw_deg)
{
    Debug_Queue_Mission_Zone(zone_target.x, push_yaw_deg,
                            Navigation_Angle_Error(push_yaw_deg, zone_search_center_deg),
                            "ALIGNED");
    nav_target_yaw_deg = push_yaw_deg; /* 保留视觉对准时的实际航向，沿此方向推进。 */
    /* 进入推送时锁存本队伍、本类货物的距离，退出时沿用同一行程。 */
    if (task.team == TASK_TEAM_RED)
    {
        safe_push_before_release_mm = cargo_zone == CARGO_ZONE_INJURED ?
                                      SAFE_PUSH_RED_INJURED_BEFORE_RELEASE_MM :
                                      SAFE_PUSH_RED_MATERIAL_BEFORE_RELEASE_MM;
    }
    else
    {
        safe_push_before_release_mm = cargo_zone == CARGO_ZONE_INJURED ?
                                      SAFE_PUSH_BLUE_INJURED_BEFORE_RELEASE_MM :
                                      SAFE_PUSH_BLUE_MATERIAL_BEFORE_RELEASE_MM;
    }
    delivery_success = 0U;
    ramp_seen = 0U;
    set_state(TASK_PUSH_BEFORE_RELEASE);
}

static uint8_t grab_has_details(void)
{
    return (uint8_t)(grab_normal_count >= 0 && grab_core_count >= 0 &&
                     grab_injured_count >= 0 && grab_danger_count >= 0);
}

/* 详细版核对分类数量；简版采用视觉结论、总数和本轮锁定类别。 */
static uint8_t check_grab_result(void)
{
    uint8_t detailed = grab_has_details();
    cargo_zone_t checked_zone;

    if (grab_result != VISION_GRAB_TRUE ||
        grab_count < 1 || grab_count > (int32_t)MISSION_MAX_MATERIAL_COUNT)
        return 0U;
    if (detailed != 0U &&
        (grab_normal_count + grab_core_count + grab_injured_count +
         grab_danger_count != grab_count || grab_danger_count != 0))
        return 0U;

    if (task.first_green_delivered == 0U)
    {
        if (task.selected_target != TASK_TARGET_NORMAL ||
            grab_count != (int32_t)MISSION_FIRST_TRIP_COUNT)
            return 0U;
        if (detailed != 0U &&
            (grab_normal_count != (int32_t)MISSION_FIRST_TRIP_COUNT ||
             grab_core_count != 0 || grab_injured_count != 0))
            return 0U;
        checked_zone = CARGO_ZONE_MATERIAL;
    }
    else if (task.selected_target == TASK_TARGET_INJURED)
    {
        if (grab_count != (int32_t)MISSION_MAX_INJURED_COUNT)
            return 0U;
        if (detailed != 0U &&
            (grab_injured_count != (int32_t)MISSION_MAX_INJURED_COUNT ||
             grab_normal_count != 0 || grab_core_count != 0))
            return 0U;
        checked_zone = CARGO_ZONE_INJURED;
    }
    else if (target_is_material(task.selected_target))
    {
        /* 普通和核心可混装；有分类数据时还要包含本次选择的类别。 */
        if (detailed != 0U &&
            (grab_injured_count != 0 ||
             (task.selected_target == TASK_TARGET_NORMAL && grab_normal_count == 0) ||
             (task.selected_target == TASK_TARGET_CORE && grab_core_count == 0)))
            return 0U;
        checked_zone = CARGO_ZONE_MATERIAL;
    }
    else
        return 0U;

    /* 简版没有分类数据，不推测或补填各类别数量。 */
    cargo_zone = checked_zone;
    task.cargo_count = (uint8_t)grab_count;
    return_to_search_point = 0U; /* 抓取复核通过，取消未完成的找寻点导航，转为运输。 */
    return 1U;
}

static uint8_t state_is_moving(task_state_t state) /* 判断当前状态是否需要执行轮速堵转检查；下面是函数实现。 */
{ /* 开始判断当前状态是否需要执行轮速堵转检查的函数体。 */
    switch (state) /* 根据状态值或调用者提供的状态快照地址选择一个分支执行。 */
    { /* 开始此分支/循环/数据定义的代码块。 */
        case TASK_EXIT_START: /* 当前状态/枚举为“按初始航向离开起点”时进入此分支。 */
        case TASK_FIRST_CENTER_TURN:
        case TASK_FIRST_CENTER_DRIVE:
        case TASK_TURN_TO_SEARCH: /* 当前状态/枚举为“先转向下一搜索点”时进入此分支。 */
        case TASK_DRIVE_TO_SEARCH: /* 当前状态/枚举为“导航到下一搜索点”时进入此分支。 */
        case TASK_SEARCH_TARGET: /* 当前状态/枚举为“转动搜索并筛选允许抓取的候选物块”时进入此分支。 */
        case TASK_SEPARATE_BACK:
        case TASK_SEPARATE_HIT:
        case TASK_SEPARATE_RETURN:
        case TASK_CAMERA_RETRY_LOW:
        case TASK_COARSE_APPROACH: /* 当前状态/枚举为“搜索视角下对准并粗接近物块”时进入此分支。 */
        case TASK_FINE_APPROACH: /* 当前状态/枚举为“近看视角下接近夹爪目标像素”时进入此分支。 */
        case TASK_RECOVERY_BACK:
        case TASK_RECOVERY_TURN:
        case TASK_FINE_REALIGN_BACK:
        case TASK_FIND_ZONE:
        case TASK_CAPTURE_BACK:
        case TASK_TURN_TO_PUSH_POINT:
        case TASK_DRIVE_TO_PUSH_POINT:
        case TASK_ALIGN_PUSH_POINT:
        case TASK_ALIGN_ZONE:
        case TASK_PUSH_BEFORE_RELEASE:
        case TASK_PUSH_AFTER_RELEASE:
        case TASK_ESCAPE_SAFE_ZONE: /* 当前状态/枚举为“保持入口航向倒退固定距离”时进入此分支。 */
            return 1U; /* 返回 1，表示此检查成立/动作完成/已取得数据；由调用者进入对应后续流程。 */
        default: /* 没有匹配到前面的分支时使用默认处理。 */
            return 0U; /* 返回 0，表示此检查未满足/动作未完成/未取得数据；由调用者按本接口约定处理。 */
    } /* 结束当前代码块，随后继续外层流程或返回调用处。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

static const char *safety_fault_name(safety_fault_t fault) /* 把安全模块故障枚举转换成任务日志原因文字。 */
{
    switch (fault) /* 根据安全模块返回的故障类型选择对应文本。 */
    {
        case SAFETY_FAULT_GYRO_OFFLINE: return "GYRO_OFFLINE"; /* 陀螺仪数据超时或未收到有效帧。 */
        case SAFETY_FAULT_PITCH: return "PITCH"; /* 俯仰角相对任务启动姿态超限。 */
        case SAFETY_FAULT_ROLL: return "ROLL"; /* 横滚角相对任务启动姿态超限。 */
        case SAFETY_FAULT_STALL: return "STALL"; /* 车轮持续有目标但实际速度过低。 */
        default: return NULL; /* 没有故障时不生成错误原因。 */
    }
}


static uint8_t state_is_recovering(task_state_t state)
{
    return (uint8_t)(state == TASK_RECOVERY_BACK || state == TASK_RECOVERY_TURN);
}

static void reset_recovery_turn_progress(void)
{
    recovery_last_yaw_deg = pose.yaw_deg;
    recovery_turn_remaining_deg = (float)recovery_direction *
        Navigation_Angle_Error(recovery_turn_yaw_deg, pose.yaw_deg);
    if (recovery_turn_remaining_deg < 0.0f) recovery_turn_remaining_deg += 360.0f;
}

/* 定点导航先对准原目标；搜索/抓取异常则换一个方向。 */
static void start_recovery_turn(const char *reason)
{
    if (recovery_resume_state == TASK_FIRST_CENTER_TURN ||
        recovery_resume_state == TASK_FIRST_CENTER_DRIVE ||
        recovery_resume_state == TASK_TURN_TO_PUSH_POINT ||
        recovery_resume_state == TASK_TURN_TO_SEARCH)
    {
        recovery_turn_yaw_deg = Navigation_Target_Yaw(&pose, nav_target_x_mm, nav_target_y_mm);
        recovery_direction = Navigation_Angle_Error(recovery_turn_yaw_deg, pose.yaw_deg) >= 0.0f ? 1 : -1;
    }
    else if (recovery_resume_state == TASK_ALIGN_PUSH_POINT)
    {
        recovery_turn_yaw_deg = task.team == TASK_TEAM_RED ?
                               PUSH_POINT_RED_YAW_DEG : PUSH_POINT_BLUE_YAW_DEG;
        recovery_direction = Navigation_Angle_Error(recovery_turn_yaw_deg, pose.yaw_deg) >= 0.0f ? 1 : -1;
    }
    else if (recovery_resume_state == TASK_EXIT_START)
    {
        recovery_turn_yaw_deg = Navigation_Normalize_Angle(
            pose.initial_yaw_deg + START_EXIT_YAW_OFFSET_DEG);
        recovery_direction = Navigation_Angle_Error(recovery_turn_yaw_deg, pose.yaw_deg) >= 0.0f ? 1 : -1;
    }
    else
    {
        recovery_turn_yaw_deg = Navigation_Normalize_Angle(
            pose.yaw_deg + (float)recovery_direction * RECOVERY_TURN_ANGLE_DEG);
    }
    if (absolute_float(Navigation_Angle_Error(recovery_turn_yaw_deg, pose.yaw_deg)) <=
        RECOVERY_TURN_TOLERANCE_DEG)
        recovery_turn_yaw_deg = Navigation_Normalize_Angle(
            pose.yaw_deg + (float)recovery_direction * RECOVERY_TURN_ANGLE_DEG);
    reset_recovery_turn_progress();
    change_state(TASK_RECOVERY_TURN, reason);
}

static void finish_recovery(void)
{
    switch (recovery_resume_state)
    {
        case TASK_TURN_TO_PUSH_POINT:
            start_return_to_push_point();
            break;
        case TASK_FIRST_CENTER_TURN:
        case TASK_FIRST_CENTER_DRIVE:
            set_state(TASK_FIRST_CENTER_TURN);
            break;
        case TASK_TURN_TO_SEARCH:
            set_search_point();
            break;
        case TASK_ALIGN_PUSH_POINT:
            nav_target_yaw_deg = task.team == TASK_TEAM_RED ?
                                 PUSH_POINT_RED_YAW_DEG : PUSH_POINT_BLUE_YAW_DEG;
            set_state(TASK_ALIGN_PUSH_POINT);
            break;
        case TASK_FIND_ZONE:
            start_push_point_retry("ZONE_RECOVER");
            break;
        case TASK_SEPARATE_BACK:
        case TASK_SEPARATE_RETURN:
            set_state(recovery_resume_state); /* 小角度转开后重试原后退动作一次。 */
            break;
        case TASK_CAMERA_RETRY_LOW:
            if (return_to_search_point != 0U)
                change_state(TASK_CAMERA_SEARCH, "RESUME_SEARCH_POINT");
            else
                set_state(TASK_CAMERA_RETRY_LOW);
            break;
        case TASK_EXIT_START:
        case TASK_CYCLE_COMPLETE:
            set_state(recovery_resume_state);
            break;
        default:
            set_state(TASK_CAMERA_SEARCH); /* 保留尚未完成的找寻点导航。 */
            break;
    }
}

static void start_recovery(task_state_t failed_state, const char *reason)
{
    uint8_t turn_only = 0U;
    uint8_t heading_only = (uint8_t)(reason != NULL && strcmp(reason, "POINT_HEADING") == 0);

    if (failed_state == TASK_RECOVERY_BACK)
    {
        if (recovery_resume_state == TASK_CYCLE_COMPLETE)
        {
            /* 仍在安全区内，继续直退；退出以前不转、不搜索已投放物块。 */
            recovery_back_distance_mm -= segment_distance_mm();
            if (recovery_back_distance_mm < 0.0f) recovery_back_distance_mm = 0.0f;
            change_state(TASK_RECOVERY_BACK, reason);
        }
        else
            start_recovery_turn(reason);
        return;
    }
    if (failed_state == TASK_RECOVERY_TURN)
    {
        recovery_direction = (int8_t)-recovery_direction;
        recovery_turn_yaw_deg = Navigation_Normalize_Angle(
            pose.yaw_deg + (float)recovery_direction * RECOVERY_TURN_ANGLE_DEG);
        reset_recovery_turn_progress();
        change_state(TASK_RECOVERY_TURN, reason);
        return;
    }

    recovery_resume_state = TASK_CAMERA_SEARCH;
    recovery_back_distance_mm = RECOVERY_BACK_DISTANCE_MM;
    recovery_direction = (int8_t)-recovery_direction;
    zone_recheck_pending = 0U;
    grab_result_pending = 0U;
    target.valid = zone_target.valid = 0U;
    memset(target_candidates, 0, sizeof(target_candidates));
    Vision_Control_Reset_PID();

    switch (failed_state)
    {
        case TASK_EXIT_START:
            recovery_resume_state = TASK_EXIT_START;
            break;
        case TASK_FIRST_CENTER_TURN:
        case TASK_FIRST_CENTER_DRIVE:
        case TASK_FIRST_SCATTER_OPEN:
        case TASK_FIRST_SCATTER_BACK:
            recovery_resume_state = TASK_FIRST_CENTER_TURN;
            turn_only = heading_only;
            break;
        case TASK_TURN_TO_SEARCH:
        case TASK_DRIVE_TO_SEARCH:
            recovery_resume_state = TASK_TURN_TO_SEARCH;
            turn_only = heading_only;
            break;
        case TASK_TURN_TO_PUSH_POINT:
        case TASK_DRIVE_TO_PUSH_POINT:
            recovery_resume_state = TASK_TURN_TO_PUSH_POINT;
            turn_only = heading_only;
            break;
        case TASK_ALIGN_PUSH_POINT:
            recovery_resume_state = TASK_ALIGN_PUSH_POINT;
            turn_only = heading_only;
            break;
        case TASK_FIND_ZONE:
        case TASK_ALIGN_ZONE:
            recovery_resume_state = TASK_FIND_ZONE;
            turn_only = heading_only;
            break;
        case TASK_CAPTURE_BACK:
            recovery_resume_state = TASK_TURN_TO_PUSH_POINT;
            /* 已确认货物保持夹紧；后退脱困后继续去推点。 */
            select_push_point();
            break;
        case TASK_SEPARATE_BACK:
        case TASK_SEPARATE_RETURN:
            task.cargo_count = 0U;
            cargo_zone = CARGO_ZONE_NONE;
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_OPEN_US);
            turn_only = 1U;
            if (separate_recovery_attempts == 0U)
            {
                separate_recovery_attempts = 1U;
                recovery_resume_state = failed_state;
            }
            else
            {
                separate_recovery_attempts = 0U;
                recovery_resume_state = TASK_CAMERA_SEARCH;
            }
            break;
        case TASK_SEPARATE_HIT:
        case TASK_SEPARATE_OPEN:
            task.cargo_count = 0U;
            cargo_zone = CARGO_ZONE_NONE;
            separate_recovery_attempts = 0U;
            recovery_resume_state = TASK_CAMERA_SEARCH;
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_OPEN_US);
            turn_only = 1U;
            break;
        case TASK_CYCLE_COMPLETE:
            recovery_resume_state = TASK_CYCLE_COMPLETE;
            turn_only = 1U;
            break;
        case TASK_PUSH_BEFORE_RELEASE:
        case TASK_RELEASE_TARGET:
        case TASK_PUSH_AFTER_RELEASE:
        case TASK_LIFT_FOR_ESCAPE:
        case TASK_ESCAPE_SAFE_ZONE:
            recovery_resume_state = TASK_CYCLE_COMPLETE;
            recovery_back_distance_mm = safe_push_before_release_mm + SAFE_PUSH_AFTER_RELEASE_MM;
            if (failed_state == TASK_ESCAPE_SAFE_ZONE)
            {
                recovery_back_distance_mm -= segment_distance_mm();
                if (recovery_back_distance_mm < 0.0f) recovery_back_distance_mm = 0.0f;
            }
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_OPEN_US);
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_LIFT, GRIPPER_LIFT_ESCAPE_US);
            break;
        default:
            task.cargo_count = 0U;
            cargo_zone = CARGO_ZONE_NONE;
            fine_realign_attempts = 0U;
            if (failed_state == TASK_CAMERA_VERIFY || failed_state == TASK_FINE_APPROACH ||
                failed_state == TASK_FINE_REALIGN_BACK || failed_state == TASK_CLOSE_GRIPPER ||
                failed_state == TASK_CHECK_TARGET ||
                failed_state == TASK_REJECT_TARGET || failed_state == TASK_CAMERA_RETRY_LOW ||
                failed_state == TASK_SEPARATE_BACK || failed_state == TASK_SEPARATE_HIT ||
                failed_state == TASK_SEPARATE_OPEN || failed_state == TASK_SEPARATE_RETURN)
                recovery_resume_state = TASK_CAMERA_RETRY_LOW;
            else
                task.selected_target = TASK_TARGET_NONE;
            search_after_safe_turn = 0U;
            PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_OPEN_US);
            break;
    }

    if (turn_only != 0U)
        start_recovery_turn(reason);
    else
        change_state(TASK_RECOVERY_BACK, reason);
}


void Task_State_Machine_Init(void) /* 清空任务上下文，初始化视觉控制与机构姿态，进入等待启动；下面是函数实现。 */
{ /* 开始清空任务上下文，初始化视觉控制与机构姿态，进入等待启动的函数体。 */
    memset(&task, 0, sizeof(task)); /* 按指定字节值初始化整段内存；这里通常用 0 清空状态。 */
    memset(&pose, 0, sizeof(pose)); /* 按指定字节值初始化整段内存；这里通常用 0 清空状态。 */
    memset(&target, 0, sizeof(target)); /* 清空当前目标坐标和稳定计数。 */
    memset(&jump_target, 0, sizeof(jump_target));
    memset(&zone_target, 0, sizeof(zone_target));
    memset(target_candidates, 0, sizeof(target_candidates)); /* 清空安全区视觉观测。 */


    task.team = TASK_TEAM_BLUE; /* 仅是初始枚举值，必须按队伍键确认后才能握手、发车。 */
    task.start_position = 0U; /* 等待拨码选择 1～4 号位。 */
    team_selected = 0U;
    previous_buttons = Other_Get_Buttons();
    cargo_zone = CARGO_ZONE_NONE; /* 更新当前确认货物应送往的区域类型；右侧计算为 “当前没有确认的合规货物”。 */
    /*
     * 更新本轮是否已经成功发送队伍指令；右侧计算为 是否需要先发送视觉重置指令 = 是否有待处理的抓取结果 =
     * 0U。
     */
    team_sent = vision_reset_pending = grab_result_pending = 0U;
    block_search_active = 0U;
    block_search_type = TASK_TARGET_NONE;
    block_search_tick = 0U;
    target_probe_phase = PROBE_IDLE;
    memset(&probe_target, 0, sizeof(probe_target));
    probe_type = TASK_TARGET_NONE;
    target_probe_tick = last_target_probe_tick = HAL_GetTick();
    target_switch_used = target_identity_locked = 0U;
    grab_check_attempts = 0U; /* 清零本状态已经发送抓取检查的次数，建立下一轮处理的初始状态。 */
    last_team_tx_tick = HAL_GetTick() - VISION_TEAM_RETRY_MS; /* 更新最近一次队伍/重置指令发送时间；数据来源：读取上电以来的毫秒计数。 */
    mission_debug_tick = HAL_GetTick(); /* 更新上次周期任务日志的时间；数据来源：读取上电以来的毫秒计数。 */
    return_to_search_point = 1U;
    initial_scatter_pending = 1U;
    stop_after_search_point = 0U;
    search_after_safe_turn = 0U;
    search_direction = 1;
    recovery_direction = -1;
    recovery_resume_state = TASK_CAMERA_SEARCH;
    sensor_resume_state = TASK_WAIT_START;
    zone_recheck_pending = zone_command_active = 0U;
    target_motion_blocked = 0U;
    target_no_target_frames = 0U;
    fine_edge_frames = fine_realign_attempts = 0U;
    separate_restart_global = 0U;
    zone_last_seen_tick = HAL_GetTick();
    zone_search_center_deg = 0.0f;
    zone_search_range_deg = VISION_ZONE_SEARCH_FIRST_DEG;
    zone_scan_direction = 1;
    zone_scan_sides = 0U;
    zone_loss_cycles = 0U;
    separate_recovery_attempts = 0U;
    delivery_success = ramp_seen = 0U;
    safe_push_before_release_mm = SAFE_PUSH_BLUE_MATERIAL_BEFORE_RELEASE_MM; /* 初始默认值；推进前按实际阵营和货物重新锁存。 */

    Vision_Control_Init(); /* 初始化视觉横向和纵向控制器以及到位计数。 */

    /*
     * 设置抓取抬升舵机，PA15/TIM2_CH1的脉宽；抓取抬升舵机，PA15/TIM2_CH1；初始化采用的抓取抬升脉宽，微秒；
     * 当前运送开始时未重新设置此值。
     */
//    PWM_Servo_Set_Pulse(SERVO_GRIPPER_LIFT, GRIPPER_LIFT_TRANSPORT_US);
    /*
     * 设置夹爪开合舵机，PB3/TIM2_CH2的脉宽；夹爪开合舵机，PB3/TIM2_CH2；夹爪打开脉宽，微秒；
     * SYS 的第二个舵机值。
     */
//    PWM_Servo_Set_Pulse(SERVO_GRIPPER_CLAW, GRIPPER_CLAW_OPEN_US);
    set_state(TASK_WAIT_START); /* 切换到“等待启动条件和启动命令”；统一切换函数会先停车、重置状态计时并执行进入动作。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

uint8_t Task_Rearm(void) /* 串口收到 @ARM 后，在停止/故障状态重新初始化任务；下面是函数实现。 */
{ /* 开始在停止/故障状态重新初始化任务并安排视觉重置的函数体。 */
    /*
     * 判断：当前任务状态  等于  “等待启动条件和启动命令”；成立时：返回 1，
     * 表示此检查成立/动作完成/已取得数据；由调用者进入对应后续流程。
     */
    if (task.state == TASK_WAIT_START) return 1U;
    /*
     * 判断：当前任务状态  不等于  “停止状态，每轮继续清零运动输出”  并且  当前任务状态  不等于  “故障状态，
     * 每轮继续清零运动输出”；成立时：返回 0，表示此检查未满足/动作未完成/未取得数据；
     * 由调用者按本接口约定处理；&& 要求相关条件同时成立。
     */
    if (task.state != TASK_STOPPED && task.state != TASK_ERROR) return 0U;

    /* 新一轮恢复上电机构位置，清空货物记录，重新与视觉握手。 */
    Task_State_Machine_Init(); /* 清空任务上下文，初始化视觉控制与机构姿态，进入等待启动。 */
    vision_reset_pending = 1U; /* 将是否需要先发送视觉重置指令设为 1，表示已成立/已准备。 */
    return 1U; /* 返回 1，表示此检查成立/动作完成/已取得数据；由调用者进入对应后续流程。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */


/* 等待发车时：单拨码选起点，队伍按键选定后记忆，PF5新按下发车。 */
static uint8_t update_hardware_selection(void)
{
    uint8_t buttons = Other_Get_Buttons();
    uint8_t switches = Other_Get_Switches();
    uint8_t pressed = (uint8_t)(buttons & (uint8_t)~previous_buttons);
    uint8_t team_red;
    task_team_t next_team;

    previous_buttons = buttons;
    if (task.state != TASK_WAIT_START) return 0U;
    switch (switches)
    {
        case SWITCH_START_1_MASK: task.start_position = 1U; break;
        case SWITCH_START_2_MASK: task.start_position = 2U; break;
        case SWITCH_START_3_MASK: task.start_position = 3U; break;
        case SWITCH_START_4_MASK: task.start_position = 4U; break;
        default: task.start_position = 0U; break; /* 全关或多开禁止发车。 */
    }
    if ((pressed & (BUTTON_TEAM_RED_MASK | BUTTON_TEAM_BLUE_MASK)) != 0U)
    {
        if (Other_Get_Team(&team_red))
        {
            next_team = team_red ? TASK_TEAM_RED : TASK_TEAM_BLUE;
            if (!team_selected || task.team != next_team)
            {
                task.team = next_team;
                team_selected = 1U;
                team_sent = 0U;
                task.vision_ready = 0U;
                last_team_tx_tick = HAL_GetTick() - VISION_TEAM_RETRY_MS;
            }
        }
        else
        {
            team_selected = 0U;
            team_sent = 0U;
            task.vision_ready = 0U;
        }
    }
    return (uint8_t)((pressed & BUTTON_GO_MASK) != 0U);
}

void Task_State_Machine_Update(void)
{
    /* 主循环反复调用：每圈处理输入，再执行 switch 中当前状态的一个分支。
     * 分支里 set_state() 会先停车、记时间，并设置新状态需要的舵机；下一圈执行新分支。
     * HAL_GetTick() 的时间差只用来判断是否等够，不会把主循环卡在这里。 */

    const gyroscope_data_t *gyro = Gyroscope_Get_Data();
    int8_t approach_result;
    uint8_t start_requested = update_hardware_selection();

    service_vision();        /* 读取视觉消息，更新物块、安全区和抓取复核结果。 */
    update_team_handshake(); /* 处理与视觉板的阵营握手。 */
    update_pose();           /* 用编码器和陀螺仪更新地图 X、Y、朝向。 */
    if (start_requested) (void)Task_Start_Mission(); /* PF5 与串口 @START 共用启动条件。 */

    /* 与 Task_Start_Mission 的放行条件一致：灯亮表示现在按启动键即可发车。 */
    Other_Set_Start_Ready((uint8_t)(
        task.state == TASK_WAIT_START && team_selected != 0U &&
        task.start_position >= 1U && task.start_position <= 4U &&
        task.vision_ready != 0U && gyro->online != 0U));

    /* 先处理故障：姿态或陀螺仪异常先停车等待；堵转进入自动脱困。 */
    if (task.state != TASK_WAIT_START &&
        task.state != TASK_STOPPED &&
        task.state != TASK_ERROR)
    {
        safety_fault_t fault;
        Safety_Protection_Update(state_is_moving(task.state));
        fault = Safety_Protection_Get_Fault();
        if (fault != SAFETY_FAULT_NONE)
        {
            if (fault != SAFETY_FAULT_STALL)
            {
                Motion_Control_Stop();
                if (task.state != TASK_WAIT_SENSOR)
                {
                    sensor_resume_state = task.state; /* 记住异常前的阶段，恢复后继续处理。 */
                    if (task.state == TASK_RECOVERY_BACK)
                    {
                        recovery_back_distance_mm -= segment_distance_mm();
                        if (recovery_back_distance_mm < 0.0f) recovery_back_distance_mm = 0.0f;
                    }
                    change_state(TASK_WAIT_SENSOR, safety_fault_name(fault));
                }
            }
            else
                start_recovery(task.state, "STALL");
            return; /* 只结束本轮更新；下一圈还会调用本函数。 */
        }
        /* 传感器恢复后，继续脱困或重新调整方向。 */
        if (task.state == TASK_WAIT_SENSOR)
        {
            if (state_is_recovering(sensor_resume_state) != 0U)
            {
                if (sensor_resume_state == TASK_RECOVERY_TURN) reset_recovery_turn_progress();
                change_state(sensor_resume_state, "SENSOR_OK");
            }
            else
                start_recovery(sensor_resume_state, "SENSOR_OK");
        }
    }

    switch (task.state)
    {

        case TASK_WAIT_START: /* 选好队伍和起点后，等待串口 @START 或 PF5 发车。 */
            break;

        /* 首次开局：离开出发区 → 到中心 → 张爪打散 → 后退，再开始找物块。 */
        case TASK_EXIT_START: /* 沿出发方向走够 START_EXIT_DISTANCE_MM，完成后进入下一阶段。 */
            if (update_start_exit())
            {
							PWM_Servo_Set_Pulse(SERVO_GRIPPER_LIFT, GRIPPER_LIFT_WORK_US); // 离开出发区后放下夹爪机构
                if (initial_scatter_pending != 0U)
                    prepare_point_navigation(SEARCH_POINT_X_MM, SEARCH_POINT_Y_MM,
                                             TASK_FIRST_CENTER_TURN);
                else
                {
                    return_to_search_point = 1U;
                    set_state(TASK_CAMERA_SEARCH);
                }
            }
            break;

        case TASK_FIRST_CENTER_TURN: /* 先原地转向地图中心。 */
            nav_target_yaw_deg = Navigation_Target_Yaw(&pose, nav_target_x_mm, nav_target_y_mm);
            if (update_turn(nav_target_yaw_deg))
                set_state(TASK_FIRST_CENTER_DRIVE);
            break;

        case TASK_FIRST_CENTER_DRIVE: /* 用开局专用速度驶入中心点附近；途中不锁定物块。 */
        {
            float center_distance;

            nav_target_yaw_deg = Navigation_Target_Yaw(&pose, nav_target_x_mm, nav_target_y_mm);
            center_distance = distance_to_navigation_target();
            if (center_distance <= FIRST_CENTER_TOLERANCE_MM)
                set_state(TASK_FIRST_SCATTER_OPEN);
            else if (center_distance > FIRST_CENTER_HEADING_CHECK_MIN_DISTANCE_MM &&
                     absolute_float(Navigation_Angle_Error(
                         nav_target_yaw_deg, pose.yaw_deg)) > NAV_DRIVE_MAX_HEADING_ERROR_DEG)
                start_recovery(task.state, "FIRST_CENTER_HEADING");
            else
                drive_with_heading(FIRST_CENTER_SPEED_COUNTS, nav_target_yaw_deg);
            break;
        }

        case TASK_FIRST_SCATTER_OPEN: /* 进入本状态时已张爪，这里只等舵机动作时间。 */
            if (HAL_GetTick() - state_started_tick >= GRIPPER_SERVO_SETTLE_MS)
                set_state(TASK_FIRST_SCATTER_BACK);
            break;

        case TASK_FIRST_SCATTER_BACK: /* 使用独立低速后退；走不出时按超时结束，避免持续满PWM堵转。 */
            if (update_separation_drive(FIRST_SCATTER_BACK_DISTANCE_MM,
                                        -FIRST_SCATTER_BACK_SPEED_RPM,
                                        segment_yaw_deg))
            {
                initial_scatter_pending = 0U;
                return_to_search_point = 0U;
                set_state(TASK_CAMERA_SEARCH);
            }
            else if (HAL_GetTick() - state_started_tick >= FIRST_SCATTER_BACK_TIMEOUT_MS)
            {
                initial_scatter_pending = 0U;
                return_to_search_point = 0U;
                change_state(TASK_CAMERA_SEARCH, "FIRST_SCATTER_BACK_TIMEOUT");
            }
            break;

        case TASK_TURN_TO_SEARCH: /* 转向找寻点；刚退出安全区时，先转开再重新搜索。 */

            if (search_after_safe_turn == 0U &&
                stop_after_search_point == 0U)
            {
                send_block_search_once(TASK_TARGET_NONE);
                if (try_lock_visible_target(TASK_COARSE_APPROACH)) break;
            }
            nav_target_yaw_deg = Navigation_Target_Yaw(&pose, nav_target_x_mm, nav_target_y_mm);
            if (update_turn(nav_target_yaw_deg))
            {
                if (search_after_safe_turn != 0U)
                {
                    search_after_safe_turn = 0U;
                    set_state(TASK_CAMERA_SEARCH);
                }
                else
                {
                    set_state(TASK_DRIVE_TO_SEARCH);
                }
            }
            break;

        case TASK_DRIVE_TO_SEARCH: /* 去找寻点，途中发现可靠目标可直接转入抓取。 */
            if (stop_after_search_point == 0U)
            {
                send_block_search_once(TASK_TARGET_NONE);
                if (try_lock_visible_target(TASK_COARSE_APPROACH)) break;
            }
            if (distance_to_navigation_target() > NAV_POINT_TOLERANCE_MM &&
                absolute_float(Navigation_Angle_Error(
                    Navigation_Target_Yaw(&pose, nav_target_x_mm, nav_target_y_mm), pose.yaw_deg)) >
                NAV_DRIVE_MAX_HEADING_ERROR_DEG)
            {
                start_recovery(task.state, "POINT_HEADING");
                break;
            }
            if (update_point_drive())
            {
                return_to_search_point = 0U; /* 真正到达找寻点后，再结束这次导航。 */
                if (stop_after_search_point != 0U)
                {
                    stop_after_search_point = 0U;
                    change_state(TASK_STOPPED, "SEARCH_POINT_REACHED");
                }
                else
                {
                    set_state(TASK_SEARCH_TARGET);
                }
            }
            break;

        case TASK_CAMERA_SEARCH: /* 相机已抬到搜索位；发搜索指令，等稳定后锁定目标。 */
            send_block_search_once(TASK_TARGET_NONE);
            if (command_sent != 0U &&
                HAL_GetTick() - command_sent_tick >= VISION_MODE_SETTLE_MS &&
                HAL_GetTick() - state_started_tick >= CAMERA_SERVO_SETTLE_MS)
            {
                if (try_lock_visible_target(TASK_COARSE_APPROACH)) break;
                if (return_to_search_point != 0U)
                {
                    set_search_point(); /* 安排导航时保留标记，途中抓取失败后还能继续去中心。 */
                }
                else
                    set_state(TASK_SEARCH_TARGET);
            }
            break;

        case TASK_SEARCH_TARGET: /* 原地慢转找物块，转够设定角度就换方向继续找。 */
            if (command_sent == 0U)
            {
                send_block_search_once(TASK_TARGET_NONE);
                search_accumulated_deg = 0.0f;
                search_last_yaw_deg = pose.yaw_deg;
            }
            if (command_sent == 0U) break;
            if (try_lock_visible_target(TASK_COARSE_APPROACH)) break;
            Motion_Control_Set_RPM(
                search_direction > 0 ? VISION_SEARCH_SPEED_RPM : -VISION_SEARCH_SPEED_RPM,
                search_direction > 0 ? -VISION_SEARCH_SPEED_RPM : VISION_SEARCH_SPEED_RPM);
            search_accumulated_deg += absolute_float(
                Navigation_Angle_Error(pose.yaw_deg, search_last_yaw_deg));
            search_last_yaw_deg = pose.yaw_deg;
            if (search_accumulated_deg >= VISION_SEARCH_FULL_TURN_DEG)
            {
                search_direction = (int8_t)-search_direction;
                search_accumulated_deg = 0.0f;
            }
            break;

        /* 抓取不合规：松爪后退 → 闭爪撞散 → 张爪后退 → 保持低位重找。 */
        case TASK_SEPARATE_BACK: /* 先保持朝向后退，给撞散留出距离。 */
            if (update_separation_drive(SEPARATE_BACK_DISTANCE_MM,
                                      -SEPARATE_BACK_SPEED_RPM,
                                      segment_yaw_deg))
                set_state(TASK_SEPARATE_HIT);
            else if (HAL_GetTick() - state_started_tick >= SEPARATE_BACK_TIMEOUT_MS)
                start_recovery(task.state, "SEPARATE_BACK_TIMEOUT");
            break;

        case TASK_SEPARATE_HIT: /* 进入时已闭爪，等合好后以160 RPM向前撞散。 */
            if (HAL_GetTick() - state_started_tick >= GRIPPER_SERVO_SETTLE_MS &&
                update_separation_drive(SEPARATE_HIT_DISTANCE_MM,
                                      SEPARATE_HIT_SPEED_RPM,
                                      segment_yaw_deg))
                set_state(TASK_SEPARATE_OPEN);
            else if (HAL_GetTick() - state_started_tick >=
                     GRIPPER_SERVO_SETTLE_MS + SEPARATE_HIT_TIMEOUT_MS)
                start_recovery(task.state, "SEPARATE_HIT_TIMEOUT");
            break;

        case TASK_SEPARATE_OPEN: /* 进入时已张爪，等张开后再后退。 */
            if (HAL_GetTick() - state_started_tick >= GRIPPER_SERVO_SETTLE_MS)
                set_state(TASK_SEPARATE_RETURN);
            break;

        case TASK_SEPARATE_RETURN: /* 退回后：有未完成的找寻点导航就恢复高位搜索；否则按原流程重找。 */
            if (update_separation_drive(SEPARATE_RETURN_DISTANCE_MM,
                                      -SEPARATE_BACK_SPEED_RPM,
                                      segment_yaw_deg))
            {
                if (separate_restart_global != 0U || return_to_search_point != 0U)
                {
                    separate_restart_global = 0U;
                    change_state(TASK_CAMERA_SEARCH, return_to_search_point != 0U ?
                                 "RESUME_SEARCH_POINT" : "CLUSTER_SCATTERED");
                }
                else
                    set_state(TASK_CAMERA_RETRY_LOW);
            }
            else if (HAL_GetTick() - state_started_tick >= SEPARATE_BACK_TIMEOUT_MS)
                start_recovery(task.state, "SEPARATE_RETURN_TIMEOUT");
            break;

        case TASK_CAMERA_RETRY_LOW: /* 低位重找；持续找不到，才抬相机回全局搜索。 */
            send_block_search_once(task.selected_target);
            if (command_sent == 0U ||
                HAL_GetTick() - command_sent_tick < VISION_MODE_SETTLE_MS ||
                HAL_GetTick() - state_started_tick < CAMERA_SERVO_SETTLE_MS) break;
            if (try_lock_visible_target(TASK_FINE_APPROACH)) break;
            if (HAL_GetTick() - state_started_tick >= VISION_REACQUIRE_TIMEOUT_MS)
            {
                set_state(TASK_CAMERA_SEARCH); /* 持续找不到原类别，恢复高位搜索并继续未完成的导航。 */
                break;
            }
            Motion_Control_Set_RPM(
                search_direction > 0 ? VISION_FINE_REACQUIRE_SPEED_RPM : -VISION_FINE_REACQUIRE_SPEED_RPM,
                search_direction > 0 ? -VISION_FINE_REACQUIRE_SPEED_RPM : VISION_FINE_REACQUIRE_SPEED_RPM);
            break;

        /* 抓取：高位接近 → 相机低头 → 精确接近 → 闭爪 → CHECK_GRAB 复核。
         * approach_result：>0 已到位，0 继续，-1 持续丢失，-2 过近未对准，-3 摇头超时，-4 长时间无进展。 */
        case TASK_COARSE_APPROACH: /* 按图像坐标纠偏前进，到低头位置就切换相机视角。 */

            approach_result = update_visual_approach(
                VISION_COARSE_TARGET_X,
                VISION_COARSE_SPEED_RPM, VISION_COARSE_MIN_SPEED_RPM,
                VISION_COARSE_STOP_Y,
                VISION_COARSE_X_TOLERANCE_PX,
                VISION_COARSE_FORWARD_X_LIMIT_PX);
            if (approach_result > 0)
                set_state(TASK_CAMERA_VERIFY);
            else if (approach_result == -3)
            {
                separate_restart_global = 1U;
                change_state(TASK_REJECT_TARGET, "VISION_SHAKE_TIMEOUT");
            }
            else if (approach_result == -4)
            {
                separate_restart_global = 1U;
                change_state(TASK_REJECT_TARGET, "VISION_NO_PROGRESS");
            }
            else if (approach_result < 0)
            {
                change_state(TASK_CAMERA_SEARCH, "TARGET_LOST"); /* 保留找寻点任务；没有可靠目标就继续导航。 */
            }
            break;

        case TASK_CAMERA_VERIFY: /* 低头时继续原搜索模式，稳定后直接精确接近。 */
            send_block_search_once(task.selected_target);
            if (command_sent != 0U &&
                HAL_GetTick() - command_sent_tick >= VISION_MODE_SETTLE_MS &&
                HAL_GetTick() - state_started_tick >= CAMERA_SERVO_SETTLE_MS)
                set_state(TASK_FINE_APPROACH);
            break;

        case TASK_FINE_APPROACH: /* 精确对准后闭爪；过近没对准时先短退重试。 */
            approach_result = update_visual_approach(
                VISION_GRAB_TARGET_X,
                VISION_FINE_SPEED_RPM, VISION_FINE_MIN_SPEED_RPM,
                VISION_FINE_STOP_Y,
                VISION_FINE_X_TOLERANCE_PX,
                VISION_FINE_FORWARD_X_LIMIT_PX);
            if (approach_result > 0)
                set_state(TASK_CLOSE_GRIPPER);
            else if (approach_result == -3)
            {
                separate_restart_global = 1U;
                change_state(TASK_REJECT_TARGET, "VISION_SHAKE_TIMEOUT");
            }
            else if (approach_result == -4)
            {
                separate_restart_global = 1U;
                change_state(TASK_REJECT_TARGET, "VISION_NO_PROGRESS");
            }
            else if (approach_result == -2)
            {
                if (fine_realign_attempts < VISION_FINE_REALIGN_MAX_ATTEMPTS)
                {
                    ++fine_realign_attempts;
                    change_state(TASK_FINE_REALIGN_BACK, "TARGET_TOO_CLOSE");
                }
                else
                {
                    /* 多次过近仍未对准，按聚集物块处理：退开、闭爪撞散、张爪后退。 */
                    separate_restart_global = 1U;
                    change_state(TASK_REJECT_TARGET, "CLUSTER_REALIGN");
                }
            }
            else if (approach_result < 0)
            {
                change_state(TASK_CAMERA_SEARCH, "TARGET_LOST"); /* 保留找寻点任务；没有可靠目标就继续导航。 */
            }
            break;

        case TASK_FINE_REALIGN_BACK: /* 短退扩大视野，再用低位重新识别。 */
            if (update_separation_drive(VISION_FINE_REALIGN_BACK_DISTANCE_MM,
                                       -VISION_FINE_REALIGN_BACK_SPEED_RPM,
                                       segment_yaw_deg))
                set_state(TASK_CAMERA_RETRY_LOW);
            else if (HAL_GetTick() - state_started_tick >= RECOVERY_BACK_TIMEOUT_MS)
                start_recovery(task.state, "REALIGN_BACK_TIMEOUT");
            break;

        case TASK_CLOSE_GRIPPER: /* 进入时已闭爪，等合拢后再让视觉复核。 */
            if (HAL_GetTick() - state_started_tick >= GRIPPER_CLOSE_SETTLE_MS)
                set_state(TASK_CHECK_TARGET);
            break;

        case TASK_CHECK_TARGET: /* 闭爪已经等待稳定，直接发 CHECK_GRAB 复核。 */
            if (grab_result_pending)
            {
                grab_result_pending = 0U;
                /* true 也要检查数量和类别；不合规就松爪撞散，不能直接运输。 */
                if (grab_result == VISION_GRAB_TRUE && grab_count < 0)
                {
                    set_state(TASK_REJECT_TARGET);
                }
                else if (check_grab_result())
                {
#if GRAB_ONLY_TEST_MODE
                    Debug_Queue_Mission_Grab(grab_check_attempts, "true",
                                             grab_count, "HOLD_STOP");
                    change_state(TASK_STOPPED, "GRAB_ONLY_DONE");
#else
                    Debug_Queue_Mission_Grab(grab_check_attempts, "true", grab_count,
                                             grab_has_details() != 0U ?
                                             "BACK_THEN_PUSH" : "BACK_THEN_PUSH_SIMPLE");
                    if (zone_recheck_pending != 0U)
                    {
                        zone_recheck_pending = 0U;
                        nav_target_yaw_deg = task.team == TASK_TEAM_RED ?
                                             PUSH_POINT_RED_YAW_DEG : PUSH_POINT_BLUE_YAW_DEG;
                        set_state(TASK_ALIGN_PUSH_POINT);
                    }
                    else
                        set_state(TASK_CAPTURE_BACK);
#endif
                }
                else
                {
                    const char *result = grab_result == VISION_GRAB_OVER ? "over" :
                                         grab_result == VISION_GRAB_TRUE ? "true" : "fail";
                    Debug_Queue_Mission_Grab(grab_check_attempts, result,
                                             grab_count, "BACK_TURN_RETRY");
                    set_state(TASK_REJECT_TARGET);
                }
            }
            else if (command_sent != 0U &&
                     HAL_GetTick() - command_sent_tick >=
                     VISION_GRAB_RESULT_TIMEOUT_MS)
            {

                /* 没收到结果只有限重试；重试耗尽走脱困，不假定抓取成功。 */
                if (grab_check_attempts < VISION_GRAB_CHECK_MAX_ATTEMPTS)
                {
                    Debug_Queue_Mission_Grab(grab_check_attempts, "timeout",
                                             -1, "RETRY_CHECK");
                    command_sent = 0U;
                }
                else
                {
                    Debug_Queue_Mission_Grab(grab_check_attempts, "timeout",
                                             -1, "BACK_TURN_RETRY");
                    start_recovery(task.state, "GRAB_TIMEOUT");
                }
            }
            else if (command_sent == 0U &&
                     Vision_Receiver_Send_Check_Grab() == HAL_OK)
            {
                /* CHECK_GRAB 发送成功后，才开始等待这一次的复核结果。 */
                command_sent = 1U;
                command_sent_tick = HAL_GetTick();
                grab_result_pending = 0U;
                ++grab_check_attempts;
                Debug_Queue_Mission_Grab(grab_check_attempts, "TX", -1, "WAIT");
            }
            break;

        case TASK_REJECT_TARGET: /* 进入时已松爪，清空货物记录，准备后退撞散。 */

            task.cargo_count = 0U;
            cargo_zone = CARGO_ZONE_NONE;
            if (HAL_GetTick() - state_started_tick >= GRIPPER_SERVO_SETTLE_MS)
                set_state(TASK_SEPARATE_BACK);
            break;

        case TASK_CAPTURE_BACK: /* 抓取合规后先直退，再选择对应推点并前往。 */
            if (update_distance_drive(CAPTURE_BACK_DISTANCE_MM,
                                      -CAPTURE_BACK_SPEED_COUNTS,
                                      segment_yaw_deg))
            {
                start_return_to_push_point();
            }
            else if (HAL_GetTick() - state_started_tick >= CAPTURE_BACK_TIMEOUT_MS)
                start_recovery(task.state, "CAPTURE_BACK_TIMEOUT"); /* 保持夹紧，脱困后继续运送。 */
            break;

        /* 合规后运输到推点，视觉对准安全区，再定距推进、释放和退出。 */
        case TASK_TURN_TO_PUSH_POINT: /* 先朝推点转向；已在推点附近则直接对正入口。 */
            if (distance_to_navigation_target() <= PUSH_POINT_STOP_MARGIN_MM)
            {
                nav_target_yaw_deg = task.team == TASK_TEAM_RED ?
                                     PUSH_POINT_RED_YAW_DEG : PUSH_POINT_BLUE_YAW_DEG;
                set_state(TASK_ALIGN_PUSH_POINT);
            }
            else
            {
                nav_target_yaw_deg = Navigation_Target_Yaw(&pose, nav_target_x_mm, nav_target_y_mm);
                if (update_turn(nav_target_yaw_deg)) set_state(TASK_DRIVE_TO_PUSH_POINT);
            }
            break;

        case TASK_DRIVE_TO_PUSH_POINT: /* 按地图坐标开向推点，偏角过大先转正。 */
            if (distance_to_navigation_target() <= PUSH_POINT_STOP_MARGIN_MM)
            {
                nav_target_yaw_deg = task.team == TASK_TEAM_RED ?
                                     PUSH_POINT_RED_YAW_DEG : PUSH_POINT_BLUE_YAW_DEG;
                set_state(TASK_ALIGN_PUSH_POINT);
            }
            else
            {
                nav_target_yaw_deg = Navigation_Target_Yaw(
                    &pose, nav_target_x_mm, nav_target_y_mm);
                if (absolute_float(Navigation_Angle_Error(nav_target_yaw_deg, pose.yaw_deg)) >
                    NAV_DRIVE_MAX_HEADING_ERROR_DEG)
                    start_recovery(task.state, "POINT_HEADING"); /* 偏得多先转正，不后退。 */
                else
                    drive_with_heading(push_point_drive_speed(), nav_target_yaw_deg);
            }
            break;

        case TASK_ALIGN_PUSH_POINT: /* 到推点或重试时先回正入口，随后必须重新找区。 */
            if (update_turn(nav_target_yaw_deg))
                set_state(TASK_FIND_ZONE);
            break;

        case TASK_FIND_ZONE: /* 持续找左右分区；未识别到时重新对正后继续找。 */
            if (HAL_GetTick() - state_started_tick < CAMERA_SERVO_SETTLE_MS)
                break;
            if (command_sent == 0U && Vision_Receiver_Send_Find_Zone() == HAL_OK)
            {
                command_sent = zone_command_active = 1U;
                command_sent_tick = HAL_GetTick();
                zone_last_seen_tick = command_sent_tick;
            }
            if (command_sent == 0U) break;
            if (zone_target_is_fresh() != 0U)
                set_state(TASK_ALIGN_ZONE);
            else if (update_zone_search() != 0U)
            {
                if (zone_loss_cycles < 255U) ++zone_loss_cycles;
                if (zone_loss_cycles >= VISION_ZONE_MAX_LOST_CYCLES)
                    start_push_point_retry("ZONE_NOT_FOUND");
            }
            break;

        case TASK_ALIGN_ZONE: /* 按视觉选中的左区或右区坐标进行对准。 */
            if (zone_target_is_fresh() == 0U)
            {
                Motion_Control_Stop();
                if (HAL_GetTick() - zone_last_seen_tick >= VISION_ZONE_SEARCH_DELAY_MS)
                {
                    if (zone_loss_cycles < 255U) ++zone_loss_cycles;
                    if (zone_loss_cycles >= VISION_ZONE_MAX_LOST_CYCLES)
                        start_push_point_retry("ZONE_LOST");
                    else
                        change_state(TASK_FIND_ZONE, "ZONE_LOST");
                }
                break;
            }
            if (HAL_GetTick() - zone_target.tick > VISION_CONTROL_HOLD_MS)
            {
                Motion_Control_Stop();
                break;
            }
            /* 视觉已经对准时优先推进，不能被同一时刻的限角判断否决。 */
            if (absolute_float(VISION_ZONE_TARGET_X - (float)zone_target.x) <=
                VISION_ZONE_X_TOLERANCE_PX)
            {
                Motion_Control_Stop();
                if (push_start_needs_retry() != 0U)
                    start_push_point_retry("PUSH_RETRY");
                else
                    start_safe_push(pose.yaw_deg);
            }
            else if (absolute_float(Navigation_Angle_Error(
                         pose.yaw_deg, zone_search_center_deg)) >=
                     VISION_ZONE_MAX_CORRECTION_DEG)
            {
                Debug_Queue_Mission_Zone(zone_target.x, pose.yaw_deg,
                                        Navigation_Angle_Error(pose.yaw_deg, zone_search_center_deg),
                                        "ZONE_ANGLE_LIMIT");
                start_push_point_retry("ZONE_ANGLE_LIMIT");
            }
            else if ((float)zone_target.x < VISION_ZONE_TARGET_X)
                Motion_Control_Set_RPM(-VISION_ZONE_ALIGN_SPEED_RPM,
                                       VISION_ZONE_ALIGN_SPEED_RPM);
            else
                Motion_Control_Set_RPM(VISION_ZONE_ALIGN_SPEED_RPM,
                                       -VISION_ZONE_ALIGN_SPEED_RPM);
            break;

        case TASK_PUSH_BEFORE_RELEASE: /* 保持入口朝向向前推，用行程和可选坡度条件判断何时松爪。 */
            drive_with_heading(NAV_PUSH_SPEED_COUNTS, nav_target_yaw_deg);
            if (ramp_seen == 0U &&
                absolute_float(Navigation_Angle_Error(
                    gyro->pitch, pitch_baseline_deg)) >=
                RAMP_PITCH_ENTER_DELTA_DEG)
            {
                ramp_seen = 1U;
                Debug_Queue_Mission_Ramp(
                    gyro->pitch, pitch_baseline_deg,
                    absolute_float(Navigation_Angle_Error(
                        gyro->pitch, pitch_baseline_deg)),
                    segment_distance_mm());
            }
            /* 走够松爪前距离；若启用了坡道检测，还必须已经检测到上坡。 */
            if (segment_distance_mm() >= safe_push_before_release_mm &&
                (RAMP_DETECTION_REQUIRED == 0U || ramp_seen != 0U))
            {
                set_state(TASK_RELEASE_TARGET);
            }
            else if (HAL_GetTick() - state_started_tick >= SAFE_PUSH_TIMEOUT_MS)
            {
                delivery_success = 0U;
                start_recovery(task.state, "PUSH_TIMEOUT");
            }
            break;

        case TASK_RELEASE_TARGET: /* 进入时已松爪，等张开后再补推。 */
            if (HAL_GetTick() - state_started_tick >= GRIPPER_SERVO_SETTLE_MS)
            {
                delivery_success = 1U;
                set_state(TASK_LIFT_FOR_ESCAPE);
            }
            break;

        case TASK_PUSH_AFTER_RELEASE: /* 补推设定距离后记本轮放置成功，再抬起夹爪机构。 */
            if (update_distance_drive(SAFE_PUSH_AFTER_RELEASE_MM,
                                      NAV_PUSH_SPEED_COUNTS,
                                      nav_target_yaw_deg))
            {
                delivery_success = 1U;
                set_state(TASK_LIFT_FOR_ESCAPE);
            }
            else if (HAL_GetTick() - state_started_tick >= SAFE_PUSH_TIMEOUT_MS)
            {
                delivery_success = 0U;
                start_recovery(task.state, "PUSH_TIMEOUT");
            }
            break;

        case TASK_LIFT_FOR_ESCAPE: /* 进入时已抬起夹爪机构，等动作时间后退出。 */
            if (HAL_GetTick() - state_started_tick >= GRIPPER_SERVO_SETTLE_MS)
                set_state(TASK_ESCAPE_SAFE_ZONE);
            break;

        case TASK_ESCAPE_SAFE_ZONE: /* 沿进入时的方向直线后退，退出安全区。 */

            if (update_distance_drive(safe_push_before_release_mm + SAFE_PUSH_AFTER_RELEASE_MM,
                                      -NAV_ESCAPE_SPEED_COUNTS,
                                      segment_yaw_deg))
            {
                set_state(TASK_CYCLE_COMPLETE);
            }
            break;

        /* 先转离安全区，再重新打开物块搜索，避免捡回已投放货物。 */
        case TASK_CYCLE_COMPLETE: /* 发送 PLACE_OK、清货物记录，准备转离安全区再找物块。 */
            if (delivery_success != 0U)
            {
                if (Vision_Receiver_Send_Place_Ok() != HAL_OK) break;
                task.first_green_delivered = 1U;
                delivery_success = 0U;
            }
            zone_command_active = 0U; /* 本轮放置结束，下轮抓取后允许重新发 FIND_ZONE。 */
            zone_target.valid = zone_target.stable_frames = 0U;
            task.cargo_count = 0U;
            task.selected_target = TASK_TARGET_NONE;
            target_switch_used = 0U;
            cargo_zone = CARGO_ZONE_NONE;
            target.valid = 0U;
            target.stable_frames = 0U;
            memset(target_candidates, 0, sizeof(target_candidates));
            return_to_search_point = 1U;
            stop_after_search_point = 0U;
            search_after_safe_turn = 1U;
            set_search_point();
            break;

        case TASK_RECOVERY_BACK: /* 通用脱困：等机构动作后直退，再转向或继续任务。 */
            if (HAL_GetTick() - state_started_tick < GRIPPER_SERVO_SETTLE_MS) break;
            if (update_separation_drive(recovery_back_distance_mm,
                                        -RECOVERY_BACK_SPEED_RPM, segment_yaw_deg))
            {
                if (recovery_resume_state == TASK_CYCLE_COMPLETE)
                    finish_recovery();
                else
                    start_recovery_turn("BACK_DONE");
            }
            else if (HAL_GetTick() - state_started_tick >= RECOVERY_BACK_TIMEOUT_MS)
                start_recovery(task.state, "BACK_TIMEOUT");
            break;

        case TASK_RECOVERY_TURN: /* 先停车释放受力，再按陀螺仪累计实际转角。 */
            if (HAL_GetTick() - state_started_tick < RECOVERY_STOP_SETTLE_MS) break;
            recovery_turn_remaining_deg -= (float)recovery_direction *
                Navigation_Angle_Error(pose.yaw_deg, recovery_last_yaw_deg);
            recovery_last_yaw_deg = pose.yaw_deg;
            if (recovery_turn_remaining_deg <= RECOVERY_TURN_TOLERANCE_DEG)
            {
                Motion_Control_Stop();
                finish_recovery();
            }
            else if (HAL_GetTick() - state_started_tick >= RECOVERY_TURN_TIMEOUT_MS)
                start_recovery(task.state, "TURN_TIMEOUT");
            else
                Motion_Control_Set_RPM(-(float)recovery_direction * RECOVERY_TURN_SPEED_RPM,
                                       (float)recovery_direction * RECOVERY_TURN_SPEED_RPM);
            break;

        case TASK_WAIT_SENSOR: /* 保持停车，传感器恢复判断在函数前面的故障处理中。 */
            Motion_Control_Stop();
            break;

        case TASK_STOPPED:
        case TASK_ERROR:
        default:
            Motion_Control_Stop();
            break;
    }

    /* 按设定周期排队记录状态、坐标和视觉目标；这里不直接等待串口发送。 */
    if (task.state != TASK_WAIT_START &&
        task.state != TASK_STOPPED &&
        task.state != TASK_ERROR &&
        HAL_GetTick() - mission_debug_tick >= MISSION_DEBUG_PERIOD_MS)
    {
        const target_observation_t *observation =
            task.state == TASK_FIND_ZONE || task.state == TASK_ALIGN_ZONE ? &zone_target : &target;
        uint32_t age = HAL_GetTick() - observation->tick;
        uint8_t usable = (uint8_t)(observation->valid != 0U &&
            observation->stable_frames >= VISION_TARGET_STABLE_FRAMES &&
            age <= (observation == &zone_target ? VISION_CONTROL_HOLD_MS :
                    VISION_BLOCK_CONTROL_HOLD_MS) &&
            (observation == &zone_target || target_motion_blocked == 0U));
        mission_debug_tick = HAL_GetTick();
        Debug_Queue_Mission_Run(
            (uint8_t)task.state, pose.x_mm, pose.y_mm, pose.yaw_deg,
            nav_target_x_mm, nav_target_y_mm, nav_target_yaw_deg,
            absolute_float(Navigation_Angle_Error(
                gyro->pitch, pitch_baseline_deg)),
            task.state == TASK_CAPTURE_BACK || task.state == TASK_ESCAPE_SAFE_ZONE ||
            task.state == TASK_RECOVERY_BACK || task.state == TASK_FINE_REALIGN_BACK ? segment_yaw_deg :
            task.state == TASK_RECOVERY_TURN ? recovery_turn_yaw_deg : nav_target_yaw_deg,
            observation->x, observation->y, age, usable,
            observation == &target ? jump_target.valid : 0U);
    }
    /* 把内部位姿复制到对外的任务数据，供状态查询和坐标输出使用。 */
    task.x_mm = pose.x_mm;
    task.y_mm = pose.y_mm;
    task.yaw_deg = pose.yaw_deg;

    /* 其他动作单步超时走自动脱困；物块搜索、找区对准和恢复等待等状态另行处理。 */
    if (task.state != TASK_WAIT_START &&
        task.state != TASK_SEARCH_TARGET &&
        task.state != TASK_FIND_ZONE &&
        task.state != TASK_ALIGN_ZONE &&
        task.state != TASK_WAIT_SENSOR &&
        state_is_recovering(task.state) == 0U &&
        task.state != TASK_STOPPED &&
        task.state != TASK_ERROR &&
        HAL_GetTick() - state_started_tick >= MISSION_ACTION_TIMEOUT_MS)
    {
        start_recovery(task.state, "TIMEOUT");
    }
}
task_state_t Task_State_Machine_Get_State(void) /* 返回当前任务状态枚举；下面是函数实现。 */
{ /* 开始返回当前任务状态枚举的函数体。 */
    return task.state; /* 向调用者返回任务上下文，保存状态、队伍、物块类别和载货信息；状态值或调用者提供的状态快照地址。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

void Task_State_Machine_Get_Context(task_context_t *context) /* 向调用者复制任务上下文与最近更新的位置；下面是函数实现。 */
{ /* 开始向调用者复制任务上下文与最近更新的位置的函数体。 */
    if (context != NULL) *context = task; /* 判断：context  不等于  空指针；成立时：更新context；右侧计算为 任务上下文。 */
} /* 结束当前代码块，随后继续外层流程或返回调用处。 */

