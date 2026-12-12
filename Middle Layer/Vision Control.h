/*
 * 模块简介：中间层：图像目标接近
 * 职责：根据目标像素与期望像素的差，计算前进量和转向量，再合成为左右轮目标速度。
 * 输入与输出：输入有效标记、目标 x/y、阈值和速度限制；
 * 返回 -1 表示无有效目标、0 表示未完成、1 表示满足到位条件。
 * 调用时机与链路：状态机粗接近和细接近状态调用；相机换视角后重置 PID 并重新接收坐标。
 * 阅读要点：左右轮=前进量减/加转向量；横向偏差大时只转向。stable_frames 当前按函数调用次数累计，
 * 不保证是新图像帧。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

#ifndef __VISION_CONTROL_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __VISION_CONTROL_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#include <stdint.h> /* 引入固定宽度整数类型，如 uint8_t、int32_t；包含头文件本身不会执行函数。 */

void Vision_Control_Init(void); /* 初始化视觉横向和纵向控制器以及到位计数；这里只声明接口，调用时才执行。 */
void Vision_Control_Reset_PID(void); /* 清除视觉控制器历史，防止切视角沿用旧误差；这里只声明接口，调用时才执行。 */
void Vision_Control_Reset_Stability(void); /* 清除接近到位的连续调用计数；这里只声明接口，调用时才执行。 */

int8_t Vision_Control_Update(uint8_t target_valid, int32_t target_x_px, /* 把图像误差变成前进和转向速度，并返回接近结果；下面是函数实现。 */
                             int32_t target_y_px, float desired_x_px, /* 声明/传入视觉物块当前纵坐标，像素；当前相机视角期望的物块横坐标，像素。 */
                             float max_forward_speed, /* 声明/传入允许的最大前进目标，RPM。 */
                             float min_forward_speed, float stop_y_px, /* 声明/传入允许的最小非零前进目标，RPM；停止前进的图像纵坐标阈值，像素。 */
                             float x_tolerance_px, /* 声明/传入到位时允许的横向像素误差。 */
                             float forward_x_limit_px); /* 声明/传入允许同时前进的最大横向像素误差。 */

#endif /* 结束这一组条件编译或头文件重复包含保护。 */
