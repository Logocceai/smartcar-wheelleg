/*
 * turn_control.h
 *
 * 原地转向控制：双环串级。
 * 外环 yaw 角度 PID（20ms）-> 目标偏航角速度；
 * 内环偏航角速度 PID（5ms）-> 左右轮差速 duty。
 * 转向只叠加到平衡环共同 duty 上，不改变平衡环本身。
 */

#ifndef CODE_TURN_CONTROL_H_
#define CODE_TURN_CONTROL_H_

#include "zf_common_headfile.h"

#define TURN_TARGET_DEFAULT         (0.0f)      // 默认目标 yaw，deg
#define TURN_KP_YAW_DEFAULT         (0.0f)      // 外环角度比例，(deg/s)/deg
#define TURN_KI_YAW_DEFAULT         (0.0f)      // 外环角度积分，(deg/s)/(deg*s)
#define TURN_KD_YAW_DEFAULT         (0.0f)      // 外环角速度阻尼，(deg/s)/(deg/s)
#define TURN_KP_RATE_DEFAULT        (0.0f)      // 内环角速度比例，duty/(deg/s)
#define TURN_KI_RATE_DEFAULT        (0.0f)      // 内环角速度积分，duty/(deg/s*s)
#define TURN_KD_RATE_DEFAULT        (0.0f)      // 内环角速度微分，duty/(deg/s)
#define TURN_YAW_RATE_MAX_DEFAULT   (300.0f)    // 外环输出限幅，目标偏航角速度 deg/s
#define TURN_MAX_DEFAULT            (500.0f)    // 内环输出限幅，差速 duty
#define TURN_DIR_DEFAULT            (1)         // 输出方向，+1/-1
#define TURN_DT                     (0.005f)    // 内环周期 5ms
#define TURN_OUTER_DT               (0.02f)     // 外环周期 20ms
#define TURN_OUTER_DIV              (4)         // 5ms x 4 = 20ms
#define TURN_PAGE                   (5)         // DFlash 第 5 页：转向参数
#define TURN_MAGIC                  (0x54524E36)// "TRN6"

typedef struct
{
    float target_yaw;   // 目标 yaw，deg
    float kp_yaw;       // 外环角度比例，(deg/s)/deg
    float ki_yaw;       // 外环角度积分，(deg/s)/(deg*s)
    float kd_yaw;       // 外环角速度阻尼，(deg/s)/(deg/s)
    float kp_rate;      // 内环角速度比例，duty/(deg/s)
    float ki_rate;      // 内环角速度积分，duty/(deg/s*s)
    float kd_rate;      // 内环角速度微分，duty/(deg/s)
    float yaw_rate_max; // 外环目标偏航角速度限幅，deg/s
    float turn_max;     // 内环差速输出限幅，duty
    int8_t dir;         // 输出方向，+1 或 -1
} turn_control_param_t;

typedef struct
{
    uint8_t enabled;    // 1=转向环已使能
    uint8_t running;    // 1=正在运行
    float target_yaw;   // 当前目标 yaw，deg
    float yaw;          // 当前 yaw，deg
    float yaw_rate;     // 当前 yaw_rate，deg/s
    float error;        // 角度误差，deg
    float rate_target;  // 外环给出的目标偏航角速度，deg/s
    float rate_error;   // 角速度误差，deg/s
    float turn;         // 当前差速输出，duty
    float integral_yaw; // 外环积分状态，deg*s
    float integral_rate;// 内环积分状态，deg/s*s
} turn_control_status_t;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     转向环初始化
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 中 speed_control_init() 之后调用 turn_control_init();
// 备注信息     从 DFlash page 5 加载参数；旧单环参数会自动换算成双环初值；
//              无效时使用默认值，不启动、不动电机。
// 实现来源     混合：flash_read_page（逐飞库）+ 校验、旧格式兼容与默认值（自写）
//-------------------------------------------------------------------------------------------------------------------
void turn_control_init(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动转向环
// 参数说明     void
// 返回参数     uint8_t     0=成功，1=平衡未使能，2=IMU 未就绪
// 使用示例     Control -> TurnLoop -> Start 在 balance_start 成功后调用
// 备注信息     启动时把当前车头方向清零为 yaw=0，因此 TargetYaw 是相对启动方向的转角；
//              清双环积分和输出，不直接改变平衡占空比。
// 实现来源     混合：balance_get_status / imu_get_data / imu_yaw_zero（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t turn_control_start(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停止转向环
// 参数说明     void
// 返回参数     void
// 使用示例     TurnLoop -> Stop、退出 TurnLoop、平衡停止时调用
// 备注信息     清双环积分和差速输出，不改变平衡状态；电机占空比由下一周期 balance_poll 写回共同 duty。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void turn_control_stop(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     转向环 5ms 调度
// 参数说明     void
// 返回参数     void
// 使用示例     主循环在 balance_poll() 之后调用 turn_control_poll();
// 备注信息     外环每 20ms 计算一次目标偏航角速度，内环每 5ms 计算差速；
//              turn > 0 为左转，左轮 = duty - turn，右轮 = duty + turn。
//              平衡停止或 IMU 未就绪时自动停止转向，不覆盖平衡停止时的零输出。
// 实现来源     混合：balance_get_status / imu_get_data / motor_set_duty（自写）
//              + 双环 PID 与限幅（自写，结构参考学长 yaw_loop / turn_loop2）
//-------------------------------------------------------------------------------------------------------------------
void turn_control_poll(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取转向环参数
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     turn_control_param_t p; turn_control_get_param(&p);
// 备注信息     返回 RAM 中的当前参数。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void turn_control_get_param(turn_control_param_t *out);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置转向环参数（只改 RAM）
// 参数说明     param       参数结构体指针
// 返回参数     void
// 使用示例     turn_control_set_param(&p);
// 备注信息     自动限幅；目标 yaw 或任一积分增益变化时清积分。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void turn_control_set_param(const turn_control_param_t *param);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     只更新转向目标 yaw
// 参数说明     target_yaw  目标 yaw，deg
// 返回参数     void
// 使用示例     目标点导航每 20ms 调用 turn_control_set_target_yaw(heading);
// 备注信息     只改目标 yaw 并限幅，不清外环/内环积分，避免导航连续更新目标时积分被反复清零。
//              目标点到达时也用它把目标改为 0。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void turn_control_set_target_yaw(float target_yaw);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取转向环状态
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     turn_control_status_t s; turn_control_get_status(&s);
// 备注信息     供 Turn Status / TurnLoop 列表显示。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void turn_control_get_status(turn_control_status_t *out);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     保存转向环参数到 DFlash
// 参数说明     void
// 返回参数     uint8_t     0=完成，1=回读校验失败
// 使用示例     Turn Param 页 KEY4 调用
// 备注信息     擦除 page 5 并写 12 个 uint32；写后回读校验。
// 实现来源     混合：flash_erase_page / flash_write_page / flash_read_page（逐飞库）
//              + 打包与校验（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t turn_control_save(void);

#endif