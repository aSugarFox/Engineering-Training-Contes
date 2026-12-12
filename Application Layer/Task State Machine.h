/*

 * 模块简介：应用层：比赛任务状态机

 * 职责：决定出发、搜索、粗接近、相机下降、细接近、夹持、检查、后退、运送零点、推进释放和退出的顺序。

 * 输入与输出：输入为视觉消息、固定队伍/起点、导航位姿与电机反馈；输出为轮速目标、舵机脉宽、视觉命令和任务日志。

 * 调用时机与链路：Application_Update 每轮推进一小步；change_state 记录时间、停车并执行进入动作，

 * 等待通过毫秒差判断。

 * 阅读要点：当前位置是编码器/陀螺仪推算值。细接近后先查蓝色再闭爪；推进超时/堵转也会释放；

 * 这些现有行为在对应行注明，并非注释已修复。

 * 文件角色：本头文件声明接口、数据类型或编译参数；包含它不会自动执行任何动作。

 */



#ifndef __TASK_STATE_MACHINE_H /* 头文件/宏保护：仅在此标记尚未定义时编译下面的内容。 */

#define __TASK_STATE_MACHINE_H /* 定义头文件保护标记，防止同一个编译单元重复展开此头文件；编译时常量，不会在运行时自动变化。 */



#include "main.h" /* 引入程序入口：连接应用层的声明和类型；包含头文件本身不会执行函数。 */



typedef enum /* 定义枚举类型，用有意义的名字表示模式/状态，避免直接使用裸数字。 */

{ /* 开始此分支/循环/数据定义的代码块。 */

    TASK_TEAM_BLUE = 0, /* 蓝队；枚举名称代表一个离散状态/编号。 */

    TASK_TEAM_RED /* 红队；枚举名称代表一个离散状态/编号。 */

} task_team_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */



typedef enum /* 定义枚举类型，用有意义的名字表示模式/状态，避免直接使用裸数字。 */

{ /* 开始此分支/循环/数据定义的代码块。 */

    TASK_TARGET_NONE = 0, /* 未选定物块类别；枚举名称代表一个离散状态/编号。 */

    TASK_TARGET_NORMAL,   /* 绿色普通物资。 */ /* 绿色普通物资；枚举名称代表一个离散状态/编号。 */

    TASK_TARGET_CORE,     /* 黑色核心物资。 */ /* 黑色核心物资；枚举名称代表一个离散状态/编号。 */

    TASK_TARGET_INJURED,  /* 橘色伤员。 */ /* 橘色伤员；枚举名称代表一个离散状态/编号。 */

    TASK_TARGET_DANGER    /* 浅蓝色危险目标。 */ /* 浅蓝色危险物块；枚举名称代表一个离散状态/编号。 */

} task_target_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */



typedef enum /* 定义枚举类型，用有意义的名字表示模式/状态，避免直接使用裸数字。 */

{ /* 开始此分支/循环/数据定义的代码块。 */

    TASK_WAIT_START = 0, /* 等待启动条件和启动命令；枚举名称代表一个离散状态/编号。 */

    TASK_EXIT_START, /* 按初始航向离开起点；枚举名称代表一个离散状态/编号。 */
    TASK_FIRST_CENTER_TURN,
    TASK_FIRST_CENTER_DRIVE,
    TASK_FIRST_SCATTER_OPEN,
    TASK_FIRST_SCATTER_BACK,

    TASK_TURN_TO_SEARCH, /* 先转向下一搜索点；枚举名称代表一个离散状态/编号。 */

    TASK_DRIVE_TO_SEARCH, /* 导航到下一搜索点；枚举名称代表一个离散状态/编号。 */

    TASK_CAMERA_SEARCH, /* 设置搜索视角和抓取工作高度并等待舵机；枚举名称代表一个离散状态/编号。 */

    TASK_SEARCH_TARGET, /* 转动搜索并筛选允许抓取的候选物块；枚举名称代表一个离散状态/编号。 */

    TASK_SEPARATE_BACK, /* 混杂或不合规时先后退。 */

    TASK_SEPARATE_HIT, /* 闭爪快速撞散物块。 */

    TASK_SEPARATE_OPEN, /* 撞散后停车张爪，等到位再后退。 */

    TASK_SEPARATE_RETURN, /* 撞散后退回原位重新识别。 */

    TASK_CAMERA_RETRY_LOW, /* 抓取失败后保持摄像头低位，按原类别发送数字搜索。 */

    TASK_COARSE_APPROACH, /* 搜索视角下对准并粗接近物块；枚举名称代表一个离散状态/编号。 */

    TASK_CAMERA_VERIFY, /* 下降摄像头并等待新视角稳定；枚举名称代表一个离散状态/编号。 */

    TASK_FINE_APPROACH, /* 近看视角下接近夹爪目标像素；枚举名称代表一个离散状态/编号。 */

    TASK_CLOSE_GRIPPER, /* 闭合夹爪并等待夹持动作完成；枚举名称代表一个离散状态/编号。 */

    TASK_CHECK_TARGET, /* 请求并检查视觉抓取结果；枚举名称代表一个离散状态/编号。 */

    TASK_REJECT_TARGET, /* 不合规时松爪并清空货物记录；枚举名称代表一个离散状态/编号。 */

    TASK_CAPTURE_BACK, /* 合规抓取后保持抓取高度并后退。 */

    TASK_TURN_TO_PUSH_POINT, /* 转向安全区正前方的推点。 */

    TASK_DRIVE_TO_PUSH_POINT, /* 导航到推点。 */

    TASK_ALIGN_PUSH_POINT, /* 在推点先用陀螺仪对正安全区大方向。 */
    TASK_FIND_ZONE, /* 向视觉发送 FIND_ZONE，等待稳定的己方分区坐标。 */
    TASK_ALIGN_ZONE, /* 根据 TARGET,ZONE 的横坐标做最后小角度对正。 */

    TASK_PUSH_BEFORE_RELEASE, /* 闭爪快速推进。 */

    TASK_RELEASE_TARGET, /* 打开夹爪释放；当前推进超时/堵转也可能进入；枚举名称代表一个离散状态/编号。 */

    TASK_PUSH_AFTER_RELEASE, /* 松爪后继续把物块推入安全区。 */

    TASK_LIFT_FOR_ESCAPE, /* 抬起机构以便倒退出安全区；枚举名称代表一个离散状态/编号。 */

    TASK_ESCAPE_SAFE_ZONE, /* 保持入口航向倒退固定距离；枚举名称代表一个离散状态/编号。 */

    TASK_CYCLE_COMPLETE, /* 完成一轮后返回地图中心；枚举名称代表一个离散状态/编号。 */

    TASK_STOPPED, /* 停止状态，每轮继续清零运动输出；枚举名称代表一个离散状态/编号。 */

    TASK_ERROR, /* 保留旧故障编号，运行异常改走自动恢复。 */

    TASK_RECOVERY_BACK, /* 松爪或保持已确认货物，限时后退。 */

    TASK_RECOVERY_TURN, /* 原地换向，结束后恢复原任务。 */

    TASK_WAIT_SENSOR, /* 姿态或陀螺仪异常时等待正常，随后自动恢复。 */

    TASK_FINE_REALIGN_BACK /* 物块太近但横向未对准时，保持低位短退后重识别。 */

} task_state_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */



typedef struct /* 定义结构体类型，把相关状态字段组织在一起供模块传递和保存。 */

{ /* 开始此分支/循环/数据定义的代码块。 */

    task_state_t state; /* 保存/定义状态值或调用者提供的状态快照地址。 */

    task_team_t team; /* 保存/定义红蓝队伍枚举。 */

    task_target_t selected_target; /* 保存/定义当前锁定的物块类别。 */

    uint8_t start_position; /* 保存/定义地图起点编号，范围 1～4。 */

    uint8_t cargo_count; /* 保存/定义当前视觉确认的载货数量。 */

    uint8_t first_green_delivered; /* 保存/定义首趟普通绿色物资是否已按任务逻辑完成运送。 */

    uint8_t vision_ready; /* 保存/定义是否收到与当前队伍匹配的 READY 确认。 */

    float x_mm; /* 保存/定义地图横坐标，单位毫米。 */

    float y_mm; /* 保存/定义地图纵坐标，单位毫米。 */

    float yaw_deg; /* 保存/定义地图航向，单位度。 */

} task_context_t; /* 完成该数据类型定义，并用末尾名称作为后续声明变量的类型。 */



void Task_State_Machine_Init(void); /* 清空任务上下文，初始化视觉控制与机构姿态，进入等待启动；这里只声明接口，调用时才执行。 */

void Task_State_Machine_Update(void); /* 服务视觉和位姿、检查任务保护，再推进当前状态的一步；这里只声明接口，调用时才执行。 */

uint8_t Task_Start_Mission(void); /* 串口收到 @START 后检查启动条件并进入出发状态；这里只声明接口，调用时才执行。 */

void Task_Stop(void); /* 切换到停止状态并请求视觉停止；这里只声明接口，调用时才执行。 */

uint8_t Task_Rearm(void); /* 串口收到 @ARM 后，在停止/故障状态重新初始化任务；这里只声明接口，调用时才执行。 */

task_state_t Task_State_Machine_Get_State(void); /* 返回当前任务状态枚举；这里只声明接口，调用时才执行。 */

void Task_State_Machine_Get_Context(task_context_t *context); /* 向调用者复制任务上下文与最近更新的位置；这里只声明接口，调用时才执行。 */



#endif /* 结束这一组条件编译或头文件重复包含保护。 */



