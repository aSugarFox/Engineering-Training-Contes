/*
 * 模块简介：中间层：里程计与地图导航
 * 职责：用编码器平均位移和陀螺仪航向估算 x/y，并提供定角转向、航向保持、定距和到点控制。
 * 输入与输出：位置单位 mm、角度单位度、轮速单位计数/10 ms；0 度朝 +X，90 度朝 +Y。
 * 调用时机与链路：启动任务时载入起点并记录 yaw 基准；状态机主循环更新 pose，再调用对应运动函数设置目标轮速。
 * 阅读要点：当前位置是推算值；编码器比例、起始摆放、轮胎打滑都会影响精度；到点允许误差与转角容差由配置控制。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

#ifndef __NAVIGATION_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __NAVIGATION_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#include <stdint.h> /* 引入固定宽度整数类型，如 uint8_t、int32_t；包含头文件本身不会执行函数。 */

typedef struct /* 定义结构体类型，把相关状态字段组织在一起供模块传递和保存。 */
{ /* 开始此分支/循环/数据定义的代码块。 */
    float x_mm; /* 保存/定义地图横坐标，单位毫米。 */
    float y_mm; /* 保存/定义地图纵坐标，单位毫米。 */
    float yaw_deg; /* 保存/定义地图航向，单位度。 */
    float initial_yaw_deg; /* 保存/定义该出发位规定的初始地图朝向。 */
    float gyro_zero_deg; /* 保存/定义开始任务时记录的陀螺仪原始 yaw。 */
    int32_t last_left_count; /* 保存/定义上一次更新地图位置时的左轮累计计数。 */
    int32_t last_right_count; /* 保存/定义上一次更新地图位置时的右轮累计计数。 */
    uint8_t initialized; /* 保存/定义导航位姿是否已经建立基准。 */
} navigation_pose_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */

float Navigation_Normalize_Angle(float angle); /* 把角度规范到 [-180,180)，处理跨越正负 180 度；这里只声明接口，调用时才执行。 */
float Navigation_Angle_Error(float target_angle, float current_angle); /* 计算目标减实际的最短有符号角度差；这里只声明接口，调用时才执行。 */
float Navigation_Target_Yaw(const navigation_pose_t *pose, /* 用 atan2 计算当前位置指向目标地图点的航向；下面是函数实现。 */
                            float target_x_mm, float target_y_mm); /* 声明/传入目标地图 X 坐标，单位毫米；目标地图 Y 坐标，单位毫米。 */

void Navigation_Initialize_Pose(navigation_pose_t *pose, uint8_t start_position); /* 载入起点并记录当前陀螺仪与编码器基准；这里只声明接口，调用时才执行。 */
void Navigation_Update_Pose(navigation_pose_t *pose); /* 用两轮平均增量和陀螺仪航向更新地图位置；这里只声明接口，调用时才执行。 */

void Navigation_Begin_Segment(int32_t *left_start, int32_t *right_start, /* 记录当前两轮累计计数及航向，作为本段运动起点；下面是函数实现。 */
                              float *segment_yaw_deg, /* 声明/传入本段定距行驶需要保持的航向。 */
                              const navigation_pose_t *pose); /* 声明/传入导航位姿，包含地图坐标、航向与里程计基准。 */
float Navigation_Segment_Distance(int32_t left_start, int32_t right_start); /* 取两轮较小行程，保证两轮都走够才完成定距动作。 */

uint8_t Navigation_Update_Turn(float target_yaw_deg, float current_yaw_deg, /* 根据航向误差原地转向，到容差内停车并等待稳定；下面是函数实现。 */
                               uint32_t *stable_tick); /* 声明/传入指向转角稳定计时起点的指针。 */
/* 推点专用转向，使用独立轮速和2度到位容差。 */
uint8_t Navigation_Update_Push_Turn(float target_yaw_deg, float current_yaw_deg,
                                    uint32_t *stable_tick);
void Navigation_Drive_With_Heading(float speed, float target_yaw_deg, /* 用航向误差修正左右轮速度，保持给定方向行驶；下面是函数实现。 */
                                   float current_yaw_deg); /* 声明/传入当前地图航向，单位度。 */
/* 输入轮速为 RPM；抓取失败退回、撞散时使用。 */
void Navigation_Drive_With_Heading_RPM(float speed_rpm, float target_yaw_deg,
                                       float current_yaw_deg);
uint8_t Navigation_Update_Distance(float distance_mm, float current_distance_mm, /* 走够指定路程则停车返回 1，否则继续按航向行驶；下面是函数实现。 */
                                   float speed, float target_yaw_deg, /* 声明/传入轮速目标或反馈，运动模块单位为计数/10 ms；期望地图航向，单位度。 */
                                   float current_yaw_deg); /* 声明/传入当前地图航向，单位度。 */
uint8_t Navigation_Update_Point(const navigation_pose_t *pose, /* 按目标地图点计算方向并行驶，到允许半径内停车返回 1；下面是函数实现。 */
                                float target_x_mm, float target_y_mm); /* 声明/传入目标地图 X 坐标，单位毫米；目标地图 Y 坐标，单位毫米。 */

#endif /* 结束这一组条件编译或头文件重复包含保护。 */
