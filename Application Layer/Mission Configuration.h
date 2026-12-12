/*
 * 模块简介：应用层参数：任务动作与规则
 * 职责：集中定义队伍起点、物块规则、地图点、阶段速度、舵机动作及超时阈值。
 * 输入与输出：图像阈值是像素，地图/推进距离是毫米，动作时间是毫秒；宏名存在不代表当前路径一定使用。
 * 调用时机与链路：任务状态机和 Debug 在编译时读取；当前为蓝队 4 号起点的完整比赛流程，启动需通过握手等条件。
 * 阅读要点：零点距入口与推进距离共用 SAFE_FRONT_STANDOFF_MM，修改地图点和动作距离前先确认单位。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

#ifndef __MISSION_CONFIGURATION_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __MISSION_CONFIGURATION_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

/* 串口控制；任务固定使用蓝队 4 号起点。 */
#define MISSION_DEFAULT_TEAM_RED           0U /* 固定队伍：1 红队，0 蓝队；编译时常量，不会在运行时自动变化。 */
#define MISSION_DEFAULT_START_POSITION     4U /* 固定起点编号，1～4；编译时常量，不会在运行时自动变化。 */
#define GRAB_ONLY_TEST_MODE                0U /* 1：跳过出发和运输，抓到首个绿色物块后闭爪停车；正式比赛改为 0。 */

#define VISION_LINK_ENABLE                 1U /* 应用是否启用视觉接收初始化及回调分发；编译时常量，不会在运行时自动变化。 */
#define VISION_DEBUG_OUTPUT                1U /* 是否保留视觉消息的调试转发功能；编译时常量，不会在运行时自动变化。 */

/* 比赛规则与视觉类别。 */
#define MISSION_MAX_MATERIAL_COUNT         3U /* 材料类抓取数量上限；不代表程序必定攒满再运送；编译时常量，不会在运行时自动变化。 */
#define MISSION_MAX_INJURED_COUNT          1U /* 伤员抓取数量要求/限制；编译时常量，不会在运行时自动变化。 */
#define MISSION_FIRST_TRIP_COUNT           1U /* 首趟绿色普通物资的要求数量；编译时常量，不会在运行时自动变化。 */
#define VISION_GRAB_CHECK_MAX_ATTEMPTS     2U /* CHECK_GRAB 超时后的最大发送次数：首次发送加一次重试。 */

#define VISION_LABEL_NORMAL                "normal" /* 视觉协议中绿色普通物资的标签字符串；编译时常量，不会在运行时自动变化。 */
#define VISION_LABEL_CORE                  "core" /* 视觉协议中黑色核心物资的标签字符串；编译时常量，不会在运行时自动变化。 */
#define VISION_LABEL_INJURED               "hurt" /* 视觉协议中橘色伤员的标签字符串；编译时常量，不会在运行时自动变化。 */
/* 后续轮次按当前要求：橙 > 黑 > 绿；数越大越优先，与视觉 config.py 同步。 */
#define TARGET_PRIORITY_INJURED            3U
#define TARGET_PRIORITY_CORE               2U
#define TARGET_PRIORITY_NORMAL             1U

#define VISION_LABEL_DANGER                "danger" /* 视觉协议中危险物块的标签字符串；编译时常量，不会在运行时自动变化。 */

/* 控制和运行日志。 */
#define ROBOT_CONTROL_PERIOD_MS            10U /* 日志/控制约定的采样周期；实际硬件周期还由 TIM6 PSC/ARR 决定；编译时常量，不会在运行时自动变化。 */
#define DEBUG_MONITOR_PERIOD_MS            50U /* 调试/标定路径使用的时间参数，毫秒；编译时常量，不会在运行时自动变化。 */
#define DEBUG_COMMAND_IDLE_MS              30U /* 调试/标定路径使用的时间参数，毫秒；编译时常量，不会在运行时自动变化。 */
#define WHEEL_PID_REPORT_MS                20U /* 调试/标定路径使用的时间参数，毫秒；编译时常量，不会在运行时自动变化。 */

/* 任务地图和路径。 */
#define START_EXIT_DISTANCE_MM             700.0f /* 开局沿初始航向前进的距离，毫米。 */
#define START_EXIT_YAW_OFFSET_DEG          (0.0f) /* 开局航向相对起点航向的偏移，单位度。 */
#define SEARCH_POINT_X_MM                  1500.0f /* 找寻点：地图中心 X，单位毫米。 */
#define SEARCH_POINT_Y_MM                  1500.0f /* 找寻点：地图中心 Y，单位毫米。 */

#define SAFE_BLUE_ENTRY_Y_MM               520.0f /* 蓝方安全区入口参考 Y，毫米；编译时常量，不会在运行时自动变化。 */
#define SAFE_RED_ENTRY_Y_MM                2480.0f /* 红方安全区入口参考 Y，毫米；编译时常量，不会在运行时自动变化。 */
#define SAFE_FRONT_STANDOFF_MM             700.0f /* 运送零点距入口的前方距离，毫米；也参与计算推进/退出距离；编译时常量，不会在运行时自动变化。 */
/* 推点：抓到物块后先到安全区正前方，再对正入口直线推进。 */
#define PUSH_POINT_BLUE_MATERIAL_X_MM      1500.0f /* 蓝队普通/核心物块的推点 X 坐标，单位毫米。 */
#define PUSH_POINT_BLUE_INJURED_X_MM       1550.0f /* 蓝队伤员物块的推点 X 坐标，单位毫米。 */
#define PUSH_POINT_BLUE_Y_MM               700.0f /* 蓝队推点 Y 坐标，单位毫米。 */
#define PUSH_POINT_BLUE_YAW_DEG            (-90.0f) /* 蓝队到达推点后车头应保持的航向，单位度。 */
#define PUSH_POINT_RED_MATERIAL_X_MM       1350.0f /* 红队普通/核心物块的推点 X 坐标，单位毫米。 */
#define PUSH_POINT_RED_INJURED_X_MM        1650.0f /* 红队伤员物块的推点 X 坐标，单位毫米。 */
#define PUSH_POINT_RED_Y_MM                1780.0f /* 红队推点 Y 坐标，单位毫米。 */
#define PUSH_POINT_RED_YAW_DEG             90.0f /* 红队到达推点后车头应保持的航向，单位度。 */
#define PUSH_POINT_STOP_MARGIN_MM          50.0f /* 距推点进入此半径即到位，毫米；按当前坐标复核。 */

#define START_EXIT_PWM_PERCENT                 60 /* 出发基础 PWM 占空比，单位 %；不使用轮速 PID。 */
#define START_EXIT_YAW_KP_PWM                  1.0f /* 航向每偏差 1 度，左右 PWM 各修正的百分点。 */
#define START_EXIT_YAW_CORRECTION_LIMIT_PWM    15.0f /* 单轮航向修正上限，单位 PWM 百分点。 */
#define NAV_PUSH_SPEED_COUNTS              900.0f /* 向安全区推进的速度，单位编码器计数/10 ms。 */
#define NAV_ESCAPE_SPEED_COUNTS            900.0f /* 放下物块后退出安全区的速度，单位编码器计数/10 ms。 */

#define SAFE_PUSH_BEFORE_RELEASE_MM        300.0f /* 闭爪推进到入口前，再松开物块。 */
#define SAFE_PUSH_AFTER_RELEASE_MM         50.0f /* 松爪后只补推一小段，避免车身深入安全区。 */
#define SAFE_ESCAPE_DISTANCE_MM            (SAFE_PUSH_BEFORE_RELEASE_MM + SAFE_PUSH_AFTER_RELEASE_MM)

#define PUSH_POINT_RETRY_BACK_DISTANCE_MM 120.0f /* 推点过近或航向错误时，夹紧货物后退的距离。 */
#define PUSH_START_MAX_DISTANCE_MM          70.0f /* 开始推送前允许偏离推点的最大距离。 */
#define PUSH_START_MAX_FORWARD_MM           40.0f /* 超过推点入口方向的最大允许前进量。 */
#define PUSH_START_MAX_YAW_ERROR_DEG        25.0f /* 开始推送前允许的最大航向误差。 */

/* 抓取不合规：先退、闭爪撞、张爪等到位、再退回低位识别。 */
#define SEPARATE_BACK_DISTANCE_MM          100.0f /* 撞散前先直线后退的距离，单位毫米。 */
#define SEPARATE_HIT_DISTANCE_MM           200.0f /* 闭合夹爪后向前撞击物块的距离，单位毫米。 */
#define SEPARATE_RETURN_DISTANCE_MM        100.0f /* 撞击完成后再次直线后退的距离，单位毫米。 */
#define SEPARATE_BACK_SPEED_RPM             50.0f /* 两次后退的轮速，50 RPM，约500计数/10 ms；调用时加负号。 */
#define SEPARATE_HIT_SPEED_RPM             100.0f /* 向前撞散的轮速，100 RPM，约1000计数/10 ms。 */

/* 搜索类别切换的等待时间。 */
#define VISION_TARGET_PROBE_INTERVAL_MS   1500U /* 后续粗接近时探查更高价值类别的间隔，毫秒。 */
#define VISION_TARGET_PROBE_WINDOW_MS      500U /* 单次探查上限，含切换模式等待，毫秒。 */
#define VISION_MODE_SETTLE_MS              200U /* 数字模式切换后的消息等待时间，单位毫秒。 */

#define CAPTURE_BACK_DISTANCE_MM           100.0f /* 抓取检查合格后、前往推点前的直线后退距离，单位毫米。 */
#define CAPTURE_BACK_SPEED_COUNTS          375.0f /* 抓取成功后直线后退的目标速度，单位编码器计数/10 ms；调用时加负号表示后退。 */
#define CAPTURE_BACK_TIMEOUT_MS            2000U /* 抓后后退最多2秒；未走够就保持夹紧并脱困。 */

/* 视觉跟踪和接近。 */
#define VISION_TEAM_RETRY_MS               500U /* 视觉未确认队伍时的重发间隔，毫秒；编译时常量，不会在运行时自动变化。 */
#define VISION_TARGET_TIMEOUT_MS           600U /* 旧目标坐标可以继续保留的时间，毫秒；不是无限追踪。 */
#define VISION_CONTROL_HOLD_MS              300U /* 安全区等非物块目标沿用旧坐标的最长时间，毫秒。 */
#define VISION_BLOCK_CONTROL_HOLD_MS        450U /* 物块短时漏检时沿用运动目标的最长时间，毫秒。 */
#define VISION_TARGET_LOST_CONTINUE_MS     1000U /* 物块失联后保持当前行驶指令的时间，毫秒。 */
#define VISION_NO_TARGET_STOP_FRAMES          3U /* 连续收到3帧未看到物块才停车，避免单帧漏检造成断续。 */
#define VISION_REACQUIRE_TIMEOUT_MS        2500U /* 原目标持续丢失这么久，才恢复全局搜索。 */
#define VISION_GRAB_RESULT_TIMEOUT_MS      1500U /* 发送 CHECK_GRAB 后等待结果的最长时间，毫秒；编译时常量，不会在运行时自动变化。 */
#define MISSION_DEBUG_PERIOD_MS            200U /* 周期位姿日志间隔；状态切换日志仍会立即输出。 */
#define VISION_TARGET_STABLE_FRAMES        2U /* 选择/使用目标需要的稳定观测次数，不含目标独立 ID；编译时常量，不会在运行时自动变化。 */
#define VISION_TARGET_STABLE_DELTA_PX      20 /* 已锁定目标累计稳定次数时允许的坐标变化，像素；编译时常量，不会在运行时自动变化。 */
#define VISION_SEARCH_STABLE_DELTA_PX      60 /* 搜索候选坐标关联允许的单轴变化，避免把相邻物块合成一个。 */
#define VISION_TRACK_MAX_JUMP_PX           80 /* 同一视角内拒绝的同类目标跳变阈值，像素；漏检超时也不放宽。 */
#define VISION_CANDIDATE_COUNT             6U /* 同时维护的候选物块数量。 */
#define VISION_COARSE_TARGET_X             316.0f /* 搜索视角期望物块横坐标，像素；编译时常量，不会在运行时自动变化。 */
#define VISION_GRAB_TARGET_X               376.0f /* 近看视角期望物块横坐标，像素；编译时常量，不会在运行时自动变化。 */
#define VISION_GRAB_TARGET_Y               445.0f /* 近看目标到达画面下沿前闭爪；实测目标通常在 Y=475 左右消失。 */
#define VISION_COARSE_X_TOLERANCE_PX       25.0f /* 粗接近到位时允许的横向误差，像素。 */
#define VISION_FINE_X_TOLERANCE_PX         30.0f /* 细接近到位时允许的横向误差，像素；编译时常量，不会在运行时自动变化。 */
#define VISION_COARSE_FORWARD_X_LIMIT_PX   45.0f /* 粗接近偏差超过此值时只转向不前进；编译时常量，不会在运行时自动变化。 */
#define VISION_FINE_FORWARD_X_LIMIT_PX     40.0f /* 细接近偏差超过此值时只转向不前进；编译时常量，不会在运行时自动变化。 */
#define VISION_COARSE_STOP_Y               400.0f /* 高位识别接近到此位置后下降摄像头。 */
#define VISION_FINE_STOP_Y                 VISION_GRAB_TARGET_Y /* 近看视角停止阈值，当前复用抓取目标 Y；编译时常量，不会在运行时自动变化。 */

#define VISION_COARSE_SPEED_RPM                90.0f /* 摄像头高位粗接近最大轮速，RPM。 */
#define VISION_COARSE_MIN_SPEED_RPM             78.0f /* 粗接近末段最低轮速，RPM。 */
#define VISION_FINE_SPEED_RPM                  50.0f /* 摄像头低位精接近最大轮速，RPM。 */
#define VISION_FINE_MIN_SPEED_RPM               12.0f /* 精接近末段最低轮速，RPM。 */
#define VISION_FINE_REACQUIRE_SPEED_RPM         15.0f /* 低位丢失目标后的原地寻找轮速，RPM。 */
#define VISION_FINE_REALIGN_TRIGGER_Y          470.0f /* 低位目标贴近画面底部时，检查是否需要退开。 */
#define VISION_FINE_REALIGN_STABLE_FRAMES       2U /* 过近且未对准连续出现两帧，再短退。 */
#define VISION_FINE_REALIGN_MAX_ATTEMPTS        2U /* 连续短退两次仍未对准，改走后退、自转恢复。 */
#define VISION_FINE_REALIGN_BACK_DISTANCE_MM   80.0f /* 目标已经过近但横向未对准时的短退距离，毫米。 */
#define VISION_FINE_REALIGN_BACK_SPEED_RPM     20.0f /* 低位短退重对准速度，RPM。 */
#define VISION_SEARCH_SPEED_RPM               13.0f /* 全局搜索物块时左右轮反向原地旋转的轮速，单位 RPM。 */
#define VISION_SEARCH_FULL_TURN_DEG        350.0f /* 搜索累计旋转到此角度仍未找到物块时，反转搜索方向，单位度。 */
/* 到达推点后，用安全区像素中心做最后的小角度对正。 */
#define VISION_ZONE_TARGET_X               280.0f /* 实车中安全区稳定可见的横坐标中心，像素。 */
#define VISION_ZONE_X_TOLERANCE_PX         40.0f /* 进入可靠可见范围后立即推进，不再追求画面绝对中心。 */
#define VISION_ZONE_ALIGN_SPEED_RPM        10.0f /* 视觉对准安全区时的原地转向轮速，单位 RPM。 */
#define VISION_ZONE_FAST_TIMEOUT_MS         1500U /* 每轮找区等待时间；未识别到就重新对正并继续找，不直接推进。 */
#define VISION_ZONE_SEARCH_SPEED_RPM       0.0f /* 快速模式不反复扫转，找不到时直接按入口方向推进。 */
#define VISION_ZONE_SEARCH_DELAY_MS        VISION_ZONE_FAST_TIMEOUT_MS /* 最多等待一次视觉结果。 */
#define VISION_ZONE_SEARCH_FIRST_DEG       0.0f /* 快速模式关闭左右扫描。 */
#define VISION_ZONE_SEARCH_MAX_DEG         0.0f /* 快速模式关闭扩大扫描。 */
#define VISION_ZONE_MAX_LOST_CYCLES          1U /* 一次找不到就进入固定入口方向推进。 */
#define VISION_ZONE_SEARCH_TOLERANCE_DEG    3.0f /* 扫转到边界后换向的角度容差，度。 */
#define VISION_ZONE_STABLE_DELTA_PX        40 /* 连续分区观测允许的最大坐标跳变，像素。 */

/* 任务舵机动作。 */
#define CAMERA_SERVO_SETTLE_MS              250U /* 切换相机视角后的稳定等待，毫秒；无位置反馈，需实车确认。 */
//#define GRIPPER_LIFT_TRANSPORT_US          1560U /* 初始化采用的抓取抬升脉宽，微秒；当前运送开始时未重新设置此值；编译时常量，不会在运行时自动变化。 */
#define GRIPPER_LIFT_WORK_US               2140U /* 搜索/抓取工作高度的抬升舵机脉宽，微秒；编译时常量，不会在运行时自动变化。 */
#define GRIPPER_LIFT_ESCAPE_US             1790U /* 退出安全区前抬升位置的舵机脉宽，微秒；编译时常量，不会在运行时自动变化。 */
#define GRIPPER_CLAW_OPEN_US               1260U /* 夹爪打开脉宽，微秒；SYS 的第二个舵机值；编译时常量，不会在运行时自动变化。 */
#define GRIPPER_CLAW_CONTAIN_US            1640U /* 夹爪闭合/夹持脉宽，微秒；编译时常量，不会在运行时自动变化。 */
#define GRIPPER_SERVO_SETTLE_MS            350U /* 松爪或退出抬升动作的等待时间，毫秒；编译时常量，不会在运行时自动变化。 */
#define GRIPPER_CLOSE_SETTLE_MS             600U /* 闭爪后等待600毫秒，再发送抓取复核。 */
/* 自动脱困：后退、自转均由主循环分步执行，不阻塞。 */
#define RECOVERY_BACK_DISTANCE_MM          100.0f /* 普通异常后退距离，毫米。 */
#define RECOVERY_BACK_SPEED_RPM             37.5f /* 脱困后退轮速，RPM。 */
#define RECOVERY_TURN_ANGLE_DEG             45.0f /* 搜索/抓取异常后换向角度，度。 */
#define RECOVERY_TURN_SPEED_RPM             13.0f /* 脱困原地转向轮速，RPM。 */
#define RECOVERY_TURN_TOLERANCE_DEG          3.0f /* 脱困转向到位容差，度。 */
#define RECOVERY_BACK_TIMEOUT_MS            2500U /* 后退超时则换向；仍在安全区内时继续直退。 */
#define RECOVERY_TURN_TIMEOUT_MS           10000U /* 转向未完成时，换方向重试。 */

/* 安全与动作超时。 */
#define RAMP_DETECTION_REQUIRED            0U /* 推进成功是否必须同时检测到坡面；0 时只依赖距离条件；编译时常量，不会在运行时自动变化。 */
#define RAMP_PITCH_ENTER_DELTA_DEG         0.8f /* 推进时记录进入坡面的俯仰变化阈值，度；编译时常量，不会在运行时自动变化。 */
#define SAFE_PUSH_TIMEOUT_MS               8000U /* 安全区推进最大时长，毫秒；当前超时也进入释放分支；编译时常量，不会在运行时自动变化。 */
#define MISSION_ACTION_TIMEOUT_MS          30000U /* 除等待/搜索/停止/错误等排除状态外的单状态最长时间，毫秒；编译时常量，不会在运行时自动变化。 */

#endif /* 结束这一组条件编译或头文件重复包含保护。 */
