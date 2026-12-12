/*
 * 模块简介：驱动层参数：硬件接线
 * 职责：集中定义引脚、输入有效电平、电机/编码器极性及舵机脉宽范围。
 * 输入与输出：宏在编译时生效；改动后必须重新编译下载。PORT/PIN 对应实际接线，US 为微秒、MS 为毫秒。
 * 调用时机与链路：Board 和各驱动初始化时使用；程序固定走完整比赛硬件初始化。
 * 阅读要点：电机正方向与编码器正方向分别标定；不能用改变 PID 增益代替修正接线或反馈极性。
 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。
 */

#ifndef __DRIVER_CONFIGURATION_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */
#define __DRIVER_CONFIGURATION_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */

#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */

/* 按键与拨码输入。 */
#define BUTTON_DEBOUNCE_MS                 20U /* 按键新电平必须保持的确认时间，毫秒；编译时常量，不会在运行时自动变化。 */
#define BUTTON_TEAM_BLUE_PORT              GPIOF /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define BUTTON_TEAM_BLUE_PIN               GPIO_PIN_5 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define BUTTON_TEAM_RED_PORT               GPIOF /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define BUTTON_TEAM_RED_PIN                GPIO_PIN_3 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define BUTTON_START_PORT                  GPIOC /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define BUTTON_START_PIN                   GPIO_PIN_13 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define BUTTON_STOP_PORT                   GPIOE /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define BUTTON_STOP_PIN                    GPIO_PIN_4 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */

#define BUTTON_TEAM_BLUE_MASK              (1U << 0) /* 输入状态位掩码，用按位与判断对应按键/拨码是否有效；编译时常量，不会在运行时自动变化。 */
#define BUTTON_TEAM_RED_MASK               (1U << 1) /* 输入状态位掩码，用按位与判断对应按键/拨码是否有效；编译时常量，不会在运行时自动变化。 */
#define BUTTON_START_MASK                  (1U << 2) /* 输入状态位掩码，用按位与判断对应按键/拨码是否有效；编译时常量，不会在运行时自动变化。 */
#define BUTTON_STOP_MASK                   (1U << 3) /* 输入状态位掩码，用按位与判断对应按键/拨码是否有效；编译时常量，不会在运行时自动变化。 */

#define DIP_SWITCH_ON_STATE                GPIO_PIN_RESET /* 拨码有效电平；RESET 表示低电平有效；编译时常量，不会在运行时自动变化。 */
#define DIP_SWITCH_DEBOUNCE_MS             20U /* 拨码新电平必须保持的确认时间，毫秒；编译时常量，不会在运行时自动变化。 */
#define DIP_SWITCH_1_PORT                  GPIOF /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define DIP_SWITCH_1_PIN                   GPIO_PIN_11 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define DIP_SWITCH_2_PORT                  GPIOF /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define DIP_SWITCH_2_PIN                   GPIO_PIN_13 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define DIP_SWITCH_3_PORT                  GPIOF /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define DIP_SWITCH_3_PIN                   GPIO_PIN_15 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define DIP_SWITCH_4_PORT                  GPIOG /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define DIP_SWITCH_4_PIN                   GPIO_PIN_1 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */

/* 电机和编码器接线方向。 */
#define MOTOR_LEFT_POLARITY                (+1) /* 左电机方向修正；逻辑前进乘此符号后设置方向引脚；编译时常量，不会在运行时自动变化。 */
#define MOTOR_RIGHT_POLARITY               (+1) /* 右电机方向修正，用于适配安装/接线方向；编译时常量，不会在运行时自动变化。 */
#define ENCODER_LEFT_POLARITY              (+1) /* 左编码器反馈方向修正；车前进时反馈应为正；编译时常量，不会在运行时自动变化。 */
#define ENCODER_RIGHT_POLARITY             (-1) /* 右编码器反馈方向修正；与电机输出极性分别标定；编译时常量，不会在运行时自动变化。 */

/* 舵机物理行程和相机标定位置。 */
//夹爪升降舵机
#define SERVO_GRIPPER_LIFT_MIN_US          500U /* 对应舵机的最小允许目标脉宽，单位微秒；编译时常量，不会在运行时自动变化。 */
#define SERVO_GRIPPER_LIFT_MID_US          1560U /* 对应舵机的上电允脉宽，单位微秒；编译时常量，不会在运行时自动变化。 */
#define SERVO_GRIPPER_LIFT_MAX_US          2500U /* 对应舵机的最大允许目标脉宽，单位微秒；编译时常量，不会在运行时自动变化。 */
//夹爪开合舵机
#define SERVO_GRIPPER_CLAW_MIN_US          500U /* 对应舵机的最小允许/目标脉宽，单位微秒；编译时常量，不会在运行时自动变化。 */
#define SERVO_GRIPPER_CLAW_MID_US          1260U /* 对应舵机的上电中位允许/目标脉宽，单位微秒；编译时常量，不会在运行时自动变化。 */
#define SERVO_GRIPPER_CLAW_MAX_US          2500U /* 对应舵机的最大允许/目标脉宽，单位微秒；编译时常量，不会在运行时自动变化。 */
//摄像头俯仰舵机
#define SERVO_CAMERA_LIFT_MIN_US           500U /* 对应舵机的最小允许/目标脉宽，单位微秒；编译时常量，不会在运行时自动变化。 */
#define SERVO_CAMERA_LIFT_MID_US           1790U /* 对应舵机的上电中位允许/目标脉宽，单位微秒；编译时常量，不会在运行时自动变化。 */
#define SERVO_CAMERA_LIFT_MAX_US           2500U /* 对应舵机的最大允许/目标脉宽，单位微秒；编译时常量，不会在运行时自动变化。 */

#define CAMERA_SEARCH_US                   1970U /* 摄像头搜索视角脉宽，微秒；图像目标使用搜索视角标定；编译时常量，不会在运行时自动变化。 */
#define CAMERA_VERIFY_US                   1790U /* 摄像头近看视角脉宽，微秒；切换后应重新采样目标；编译时常量，不会在运行时自动变化。 */

/* 陀螺仪通信。 */
#define GYRO_OFFLINE_TIMEOUT_MS            500U /* 没有有效角度帧超过此时间则离线，毫秒；编译时常量，不会在运行时自动变化。 */

/* 电机、LED和蜂鸣器引脚。 */
#define MOTOR_LEFT_PWM_CHANNEL             TIM_CHANNEL_3 /* 电机 PWM 所用 TIM1 通道；需与 PCB 输出引脚一致；编译时常量，不会在运行时自动变化。 */
#define MOTOR_LEFT_DIR1_PORT               GPIOC /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define MOTOR_LEFT_DIR1_PIN                GPIO_PIN_8 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define MOTOR_LEFT_DIR2_PORT               GPIOC /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define MOTOR_LEFT_DIR2_PIN                GPIO_PIN_9 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define MOTOR_RIGHT_PWM_CHANNEL            TIM_CHANNEL_4 /* 电机 PWM 所用 TIM1 通道；需与 PCB 输出引脚一致；编译时常量，不会在运行时自动变化。 */
#define MOTOR_RIGHT_DIR1_PORT              GPIOB /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define MOTOR_RIGHT_DIR1_PIN               GPIO_PIN_14 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define MOTOR_RIGHT_DIR2_PORT              GPIOB /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define MOTOR_RIGHT_DIR2_PIN               GPIO_PIN_15 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */

#define LED_PORT                           GPIOE /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define LED_PIN                            GPIO_PIN_2 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define BUZZER_PORT                        GPIOD /* 该信号所在的 GPIO 端口地址，必须与实际接线一致；编译时常量，不会在运行时自动变化。 */
#define BUZZER_PIN                         GPIO_PIN_11 /* 该信号的 GPIO 引脚位掩码，配合对应 PORT 使用；编译时常量，不会在运行时自动变化。 */
#define BUZZER_ON_STATE                    GPIO_PIN_SET /* 蜂鸣器开启时的有效电平；编译时常量，不会在运行时自动变化。 */

#endif /* 结束这一组条件编译或头文件重复包含保护。 */
