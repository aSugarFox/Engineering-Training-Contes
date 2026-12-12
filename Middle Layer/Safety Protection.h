/*
 * 模块简介：中间层：机器人安全检测
 * 职责：集中检查陀螺仪离线、相对启动姿态倾斜和车轮持续堵转，并保存本轮故障类型。
 * 输入与输出：输入为陀螺仪、轮速控制快照及任务层传入的堵转监测开关；输出为 safety_fault_t。
 * 调用时机与链路：应用启动时初始化；任务开始时记录姿态基准；任务状态机每轮请求更新并决定故障后的动作。
 * 阅读要点：本模块只负责发现故障，不直接停车或切换比赛状态；推进安全区堵转等特殊处理仍由任务状态机决定。
 * 文件角色：本头文件声明安全故障枚举和检测接口；包含它不会自动执行任何动作。
 */

#ifndef __SAFETY_PROTECTION_H /* 头文件保护：仅在此标记尚未定义时编译下面内容。 */
#define __SAFETY_PROTECTION_H /* 定义头文件保护标记，防止同一编译单元重复展开。 */

#include <stdint.h> /* 引入 uint8_t 等固定宽度整数类型。 */

typedef enum /* 用离散枚举表示当前检测到的安全故障。 */
{
    SAFETY_FAULT_NONE = 0, /* 没有检测到故障。 */
    SAFETY_FAULT_GYRO_OFFLINE, /* 陀螺仪没有新鲜有效数据。 */
    SAFETY_FAULT_PITCH, /* 俯仰角相对任务启动基准超限。 */
    SAFETY_FAULT_ROLL, /* 横滚角相对任务启动基准超限。 */
    SAFETY_FAULT_STALL /* 至少一侧车轮持续满足有目标但实际速度过低。 */
} safety_fault_t;

void Safety_Protection_Init(void); /* 清空姿态基准、堵转计时和当前故障。 */
void Safety_Protection_Set_Attitude_Baseline(float pitch_deg, float roll_deg); /* 记录本轮任务启动时的俯仰和横滚基准。 */
void Safety_Protection_Reset_Stall(void); /* 状态切换时清除上一运动阶段的5秒行程窗口。 */
void Safety_Protection_Update(uint8_t monitor_stall); /* 更新姿态和堵转检测；monitor_stall 为 0 时不检查堵转。 */
safety_fault_t Safety_Protection_Get_Fault(void); /* 返回最近一次更新得到的故障类型。 */

#endif /* __SAFETY_PROTECTION_H */
