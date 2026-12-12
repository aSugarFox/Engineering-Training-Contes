/*
 * 模块简介：中间层参数：反馈控制
 * 职责：集中定义轮速 PID、前馈、PWM 缓变、编码器比例、起点位姿以及导航/视觉控制增益。
 * 输入与输出：轮速 COUNTS 是计数/10 ms，PWM 是百分比，MM 是毫米，DEG 是角度，PX 是图像像素。
 * 调用时机与链路：Motion Control、PID、Navigation 和 Vision Control 编译时读取；
 * 宏本身不会自动改变 TIM6 的硬件周期。
 * 阅读要点：先校准方向与编码器比例，再调轮速环、导航和视觉外环；前馈/最低速度会限制靠近目标时能减到多慢。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

#ifndef __CONTROL_CONFIGURATION_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __CONTROL_CONFIGURATION_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

/* 左右轮速度PID，单位为编码器计数/10 ms。 */
#define WHEEL_LEFT_KP                      0.04f /* 左轮比例增益，输入计数/10 ms 误差，输出 PWM 修正；编译时常量，不会在运行时自动变化。 */
#define WHEEL_LEFT_KI                      0.001f /* 左轮每次 10 ms 更新的积分增益；编译时常量，不会在运行时自动变化。 */
#define WHEEL_LEFT_KD                      0.0f /* 左轮反馈微分增益；0 表示不使用 D 项；编译时常量，不会在运行时自动变化。 */
#define WHEEL_RIGHT_KP                     0.06f /* 右轮比例增益，允许与左轮不同以适配电机差异；编译时常量，不会在运行时自动变化。 */
#define WHEEL_RIGHT_KI                     0.001f /* 右轮每次 10 ms 更新的积分增益；编译时常量，不会在运行时自动变化。 */
#define WHEEL_RIGHT_KD                     0.0f /* 右轮反馈微分增益；0 表示不使用 D 项；编译时常量，不会在运行时自动变化。 */
#define WHEEL_PID_PWM_LIMIT                100.0f /* 闭环 PWM 绝对值上限，百分比，不是目标轮速；编译时常量，不会在运行时自动变化。 */
#define WHEEL_PID_I_LIMIT                  20.0f /* 常规阶段积分贡献上限，单位 PWM 百分点。 */
#define WHEEL_PID_FEEDFORWARD_PERCENT      35.0f /* 非零目标时叠加的方向前馈，PWM 百分点；并非按目标大小线性缩放；编译时常量，不会在运行时自动变化。 */
#define WHEEL_START_BOOST_MIN_TARGET_COUNTS 200.0f /* 目标低于此值时禁用启动助力，避免视觉低速对准突然加速。 */
#define WHEEL_START_BOOST_ENTER_SPEED_COUNTS 20.0f /* 实测速率低于此值并持续一段时间，判定为未起步或堵转。 */
#define WHEEL_START_BOOST_RELEASE_SPEED_COUNTS 100.0f /* 实测速率达到此值后开始退出启动助力。 */
#define WHEEL_START_BOOST_PWM_PERCENT      55.0f /* 启动/堵转时立即使用的固定 PWM；取自直接 PWM 实车恢复测试。 */
#define WHEEL_START_BOOST_RELEASE_TICKS     3U /* 连续 3 个控制周期达到释放速度后恢复 PID 输出。 */
#define WHEEL_SPEED_LIMIT_COUNTS           1800.0f /* 左右轮目标速度绝对值上限，计数/10 ms；编译时常量，不会在运行时自动变化。 */
#define WHEEL_PWM_RAMP_STEP_PERCENT        2 /* 速度闭环每 10 ms 允许的 PWM 变化量，百分点；直接 PWM/停车不经过此限制；编译时常量，不会在运行时自动变化。 */

/* 左右轮编码器每转一圈的实测计数，用于 RPM 与计数/10 ms 互换。 */
#define WHEEL_LEFT_COUNTS_PER_REV          59989.0f /* 左轮实测每机械圈 59989 个计数；符号由编码器极性单独处理。 */
#define WHEEL_RIGHT_COUNTS_PER_REV         60010.0f /* 右轮实测每机械圈 60010 个计数；符号由编码器极性单独处理。 */
#define WHEEL_RPM_TIMEBASE                 6000.0f /* 一分钟包含 6000 个 10 ms 控制周期。 */

/* 里程计和陀螺仪标定。 */
#define ROBOT_ENCODER_COUNTS_PER_MM        335.31f /* 编码器计数到毫米的换算比例，需用实测距离标定；编译时常量，不会在运行时自动变化。 */
#define ROBOT_GYRO_YAW_SIGN                (+1.0f) /* 陀螺仪 yaw 到地图航向变化的符号修正；编译时常量，不会在运行时自动变化。 */

/* 机器人姿态和车轮堵转安全阈值。 */
#define ROBOT_PITCH_EMERGENCY_DEG          25.0f /* 相对任务启动基准的俯仰变化保护阈值，单位度。 */
#define ROBOT_ROLL_EMERGENCY_DEG           20.0f /* 相对任务启动基准的横滚变化保护阈值，单位度。 */
#define MOTOR_STALL_TARGET_COUNTS          20.0f /* 单轮目标速度达到此幅值才启用该轮堵转判断，单位计数/10 ms。 */
#define MOTOR_STALL_PWM_PERCENT            20 /* 开环单轮 PWM 绝对值达到此百分数时启用堵转判断。 */
#define MOTOR_STALL_MIN_MOVEMENT_COUNTS  2000U /* 5秒窗口内被命令车轮至少应累计移动的编码器计数。 */
#define MOTOR_STALL_TIMEOUT_MS             5000U /* 已命令车轮转动但5秒累计行程不足才保护；PID和开环均适用。 */

/* 四个出发位的世界坐标，单位mm和度。 */
#define START_1_X_MM                       150.0f /* 指定起点的地图坐标，单位毫米；由编号选择对应起始位置；编译时常量，不会在运行时自动变化。 */
#define START_1_Y_MM                       2850.0f /* 指定起点的地图坐标，单位毫米；由编号选择对应起始位置；编译时常量，不会在运行时自动变化。 */
#define START_1_YAW_DEG                    (-90.0f) /* 指定起点的初始地图航向，单位度；与陀螺仪原始 yaw 分开保存；编译时常量，不会在运行时自动变化。 */
#define START_2_X_MM                       2850.0f /* 指定起点的地图坐标，单位毫米；由编号选择对应起始位置；编译时常量，不会在运行时自动变化。 */
#define START_2_Y_MM                       2850.0f /* 指定起点的地图坐标，单位毫米；由编号选择对应起始位置；编译时常量，不会在运行时自动变化。 */
#define START_2_YAW_DEG                    (-90.0f) /* 指定起点的初始地图航向，单位度；与陀螺仪原始 yaw 分开保存；编译时常量，不会在运行时自动变化。 */
#define START_3_X_MM                       150.0f /* 指定起点的地图坐标，单位毫米；由编号选择对应起始位置；编译时常量，不会在运行时自动变化。 */
#define START_3_Y_MM                       150.0f /* 指定起点的地图坐标，单位毫米；由编号选择对应起始位置；编译时常量，不会在运行时自动变化。 */
#define START_3_YAW_DEG                    90.0f /* 指定起点的初始地图航向，单位度；与陀螺仪原始 yaw 分开保存；编译时常量，不会在运行时自动变化。 */
#define START_4_X_MM                       2850.0f /* 指定起点的地图坐标，单位毫米；由编号选择对应起始位置；编译时常量，不会在运行时自动变化。 */
#define START_4_Y_MM                       150.0f /* 指定起点的地图坐标，单位毫米；由编号选择对应起始位置；编译时常量，不会在运行时自动变化。 */
#define START_4_YAW_DEG                    90.0f /* 指定起点的初始地图航向，单位度；与陀螺仪原始 yaw 分开保存；编译时常量，不会在运行时自动变化。 */

/* 导航闭环。 */
#define NAV_DRIVE_SPEED_COUNTS            1050.0f /* 距推点较远时的高速导航速度，计数/10 ms。 */
#define NAV_DRIVE_MEDIUM_SPEED_COUNTS        750.0f /* 距推点150～400 mm时的减速导航速度。 */
#define NAV_DRIVE_SLOW_SPEED_COUNTS          450.0f /* 距推点80～150 mm时的低速导航速度。 */
#define NAV_DRIVE_MEDIUM_DISTANCE_MM         400.0f /* 进入推点中速段的剩余距离。 */
#define NAV_DRIVE_SLOW_DISTANCE_MM           150.0f /* 进入推点低速段的剩余距离。 */
#define NAV_TURN_MIN_SPEED_COUNTS         200.0f
#define NAV_TURN_MAX_SPEED_COUNTS         550.0f
#define NAV_TURN_KP                        2.5f
#define NAV_YAW_HOLD_KP                    3.0f /* 直行航向每偏差1度，左右轮各修正的计数/10 ms。 */
#define NAV_YAW_CORRECTION_LIMIT           150.0f
#define NAV_DRIVE_MAX_HEADING_ERROR_DEG    45.0f /* 到点导航方向误差超过此角度时先原地转向；编译时常量，不会在运行时自动变化。 */
#define NAV_TURN_TOLERANCE_DEG             5.0f /* 认为已对正的航向误差范围，正负度数；编译时常量，不会在运行时自动变化。 */
#define NAV_TURN_SETTLE_MS                 100U /* 停在角度容差内需要保持的时间，毫秒；编译时常量，不会在运行时自动变化。 */
#define NAV_POINT_TOLERANCE_MM             200.0f /* 进入目标点此半径内即认为到达，毫米；编译时常量，不会在运行时自动变化。 */

/* 推点专用转向：前往推点前转向、到点后对正安全区时使用。 */
#define NAV_PUSH_TURN_MIN_SPEED_COUNTS    280.0f /* 最低转向轮速，计数/10 ms，约18 RPM。 */
#define NAV_PUSH_TURN_MAX_SPEED_COUNTS    550.0f /* 最高转向轮速，计数/10 ms，约45 RPM。 */
#define NAV_PUSH_TURN_KP                    2.5f /* 角差每增加1度，转向轮速增加的计数/10 ms。 */
#define NAV_PUSH_TURN_TOLERANCE_DEG         2.0f /* 角差进入正负2度并稳定100 ms后完成。 */

/* 抓取失败退回/撞散：按 RPM 行驶，并用陀螺仪保持航向。 */
#define NAV_YAW_HOLD_KP_RPM                0.075f
#define NAV_YAW_CORRECTION_LIMIT_RPM       2.5f

/* 视觉横向和距离 PID，输出单位 RPM。 */
#define VISION_TURN_KP                        0.04f
#define VISION_TURN_KI                     0.0f /* 视觉横向积分增益；当前控制器积分上限为 0，启用积分需同步设计限幅；编译时常量，不会在运行时自动变化。 */
#define VISION_TURN_KD                     0.0f /* 视觉横向反馈微分增益，注意视觉更新频率；编译时常量，不会在运行时自动变化。 */
#define VISION_TURN_OUTPUT_LIMIT_RPM        15.0f /* 视觉左右对准的最大轮速修正，单位RPM。 */
#define VISION_TURN_MIN_SPEED_RPM           15.0f /* 视觉原地对准的最低轮速，单位RPM。 */
#define VISION_DISTANCE_KP                    0.10f
#define VISION_DISTANCE_KI                 0.0f /* 视觉纵向积分增益；当前积分上限为 0；编译时常量，不会在运行时自动变化。 */
#define VISION_DISTANCE_KD                 0.0f /* 视觉纵向反馈微分增益；编译时常量，不会在运行时自动变化。 */
#define VISION_DISTANCE_OUTPUT_LIMIT_RPM     30.0f
#define VISION_APPROACH_STABLE_FRAMES      2U /* 连续两帧到位即进入下一步，避免目标贴近画面下沿后丢失。 */

#endif /* 结束这一组条件编译或头文件重复包含保护。 */

