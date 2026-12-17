/*
 * speed_control.h
 *
 * 直线前进速度环：目标 RPM -> PID -> 腿端 x -> 五连杆腿。
 * 速度环只动腿，平衡环仍只动轮。
 */

#ifndef CODE_SPEED_CONTROL_H_
#define CODE_SPEED_CONTROL_H_

#include "zf_common_headfile.h"

#define SPEED_TARGET_DEFAULT    (10.0f)     // 默认目标前进速度，RPM
#define SPEED_WHEEL_D_MM        (64.0f)     // 轮径，mm
#define SPEED_RPM_TO_MMS        (3.14159265f * SPEED_WHEEL_D_MM / 60.0f) // 1 RPM = 3.351 mm/s
#define SPEED_KP_DEFAULT        (0.01f)     // mm/RPM
#define SPEED_KI_DEFAULT        (0.0f)      // mm/(RPM*s)
#define SPEED_KD_DEFAULT        (0.0f)      // mm/(RPM/s)
#define SPEED_OUT_RATE_DEFAULT  (20.0f)    // 输出变化率限制，mm/s，0=不限
#define SPEED_OUT_RATE_LIMIT    (500.0f)   // 变化率硬上限，mm/s
#define SPEED_X_LIMIT           (50.0f)     // 腿端 x 内部硬限幅，mm（不开放菜单）

// 速度环停止原因，显示为 R:00X
#define SPEED_STOP_NONE         (0)         // 未运行/无原因
#define SPEED_STOP_USER         (1)         // 用户 Stop
#define SPEED_STOP_BAL_IMU      (2)         // 平衡停止：IMU 未就绪
#define SPEED_STOP_BAL_FALL     (3)         // 平衡停止：跌倒
#define SPEED_STOP_MOTOR        (4)         // 电机离线
#define SPEED_STOP_MENU         (5)         // 菜单退出/切换
#define SPEED_STOP_SAVE         (6)         // 参数保存
#define SPEED_STOP_START_FAIL   (7)         // 启动失败
#define SPEED_STOP_BALANCE      (8)         // 其他平衡停止
#define SPEED_PAGE              (4)         // DFlash 第 4 页（0=settings，1=trim，3=balance）
#define SPEED_MAGIC             (0x53504D34) // "SPM4"

typedef struct
{
    float target_rpm;   // 目标前进速度，RPM
    float kp;           // 比例，mm/RPM
    float ki;           // 积分，mm/(RPM*s)
    float kd;           // 微分，mm/(RPM/s)
    float out_rate;     // 输出变化率限制，mm/s，0=不限
} speed_control_param_t;

typedef struct
{
    uint8_t enabled;    // 1=速度环已使能
    uint8_t running;    // 1=速度环当前在运行（enabled 且未停）
    uint8_t stop_reason;// 停止原因，见 SPEED_STOP_*
    float target;       // 当前目标 RPM
    float actual;       // 实际前进 RPM
    float out;          // PID 限幅前输出，mm
    float x;            // 实际下发腿端 x，mm
    float integral;     // 积分状态
} speed_control_status_t;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     速度环初始化
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 中 balance_init() 之后调用 speed_control_init();
// 备注信息     只设置默认参数并清状态，不启动速度环，不动腿。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void speed_control_init(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动速度环
// 参数说明     void
// 返回参数     uint8_t     0=成功，1=平衡未使能，2=电机离线
// 使用示例     Control -> Forward 在 balance_start 成功后调用
// 备注信息     要求平衡已运行、电机在线；成功后清积分，腿端 x 归 0。
// 实现来源     混合：balance_get_status / motor_get_data / leg_kinematics_set_x（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t speed_control_start(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停止速度环
// 参数说明     void
// 返回参数     void
// 使用示例     Control -> Stop、退出 Control、平衡停止时调用
// 备注信息     清积分和输出，腿端 x 归 0；不改变平衡状态。
// 实现来源     混合：leg_kinematics_set_x（自写）+ 状态清零（自写）
//-------------------------------------------------------------------------------------------------------------------
void speed_control_stop(void);
void speed_control_stop_with_reason(uint8_t reason);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     速度环 20ms 调度
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 主循环每 5ms 调用 speed_control_poll();
// 备注信息     内部 4 分频，20ms 算一次 PID；平衡停止或电机离线时自动停。
//              输出 x = -out：目标速度正=前进，倒立摆需要车身前倾，腿端 x 取负。
// 实现来源     混合：balance_get_status / motor_get_data（自写）
//              + PID 与限幅（自写）+ leg_kinematics_set_x（自写）
//-------------------------------------------------------------------------------------------------------------------
void speed_control_poll(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置速度环运行目标（只改运行目标，不改保存参数）
// 参数说明     target_rpm  运行目标速度，RPM，负数按 0 处理
// 返回参数     void
// 使用示例     目标点导航到点时调用 speed_control_set_target_rpm(0.0f);
// 备注信息     只修改本次运行目标，不改 Speed Param 中保存的巡航速度；
//              下次 speed_control_start() 会重新从 g_param.target_rpm 取巡航目标。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void speed_control_set_target_rpm(float target_rpm);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取速度环参数
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     speed_control_param_t p; speed_control_get_param(&p);
// 备注信息     供 Control Param 页显示和编辑。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void speed_control_get_param(speed_control_param_t *out);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置速度环参数（只改 RAM）
// 参数说明     param       参数结构体指针
// 返回参数     void
// 使用示例     speed_control_set_param(&p);
// 备注信息     自动限幅；目标或 Ki 变化时清积分，避免旧积分残留。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void speed_control_set_param(const speed_control_param_t *param);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取速度环状态
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     speed_control_status_t s; speed_control_get_status(&s);
// 备注信息     供 Control Status 页显示目标、实际、输出和 x。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void speed_control_get_status(speed_control_status_t *out);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     保存速度环参数到 DFlash
// 参数说明     void
// 返回参数     uint8_t     0=完成，1=回读校验失败
// 使用示例     Speed Param 页 KEY4 调用
// 备注信息     擦除 page 4 并写 7 个 uint32；写后回读校验，失败返回 1。
// 实现来源     混合：flash_erase_page / flash_write_page / flash_read_page（逐飞库）
//              + 打包与校验（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t speed_control_save(void);

#endif
