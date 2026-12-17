/*
 * ins.c
 *
 * 航位推算（INS）：用轮速前进分量和 IMU yaw 积分出平面位置。
 * 坐标：X 向前、Y 向左，单位 mm；yaw 左转为正。
 */

#include "ins.h"
#include "imu.h"
#include "motor.h"
#include "speed_control.h"
#include <math.h>

#define INS_DEG_TO_RAD      (0.01745329f)   // 角度转弧度
#define INS_DT_MAX_MS       (50)            // 单次积分最大时间间隔，防止屏幕/Flash 阻塞造成跳变

static ins_data_t g_ins;
static uint32_t g_last_ms;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     惯导初始化
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 中 motor_init / imu_init 之后调用 ins_init();
// 备注信息     位置、速度和航向清零，记录上次积分时刻；不启动电机、不清 IMU 零偏。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void ins_init(void)
{
    g_ins.x = 0.0f;
    g_ins.y = 0.0f;
    g_ins.speed = 0.0f;
    g_ins.yaw = 0.0f;
    g_ins.ready = 1;
    g_last_ms = system_getval_ms();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     惯导位置清零
// 参数说明     void
// 返回参数     void
// 使用示例     Driving Start、INS 页 KEY3 调用 ins_reset();
// 备注信息     只把 x/y 清零并重置积分时刻；yaw 清零需另行调用 imu_yaw_zero()。
//              主循环调用。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void ins_reset(void)
{
    g_ins.x = 0.0f;
    g_ins.y = 0.0f;
    g_ins.speed = 0.0f;
    g_last_ms = system_getval_ms();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     惯导周期积分
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 主循环每 5ms 调用 ins_poll();
// 备注信息     读取轮速快照和 IMU 快照，用实际经过时间积分：
//              x += v × cos(yaw) × dt，y += v × sin(yaw) × dt；
//              v = 0.5 × (L - R) × 每 RPM 轮速换算，单位 mm/s；
//              电机离线或 IMU 未就绪时不积分，只刷新显示量。
//              只在主循环调用；轮速来自 UART3 接收中断，IMU 来自 2ms PIT 中断。
// 实现来源     混合：motor_get_data / imu_get_data（自写）+ 航位推算积分（自写）
//-------------------------------------------------------------------------------------------------------------------
void ins_poll(void)
{
    motor_data_t motor;
    imu_data_t imu;
    uint32_t now;
    uint32_t dt_ms;
    float v;
    float yaw_rad;
    float dt;

    if (!g_ins.ready)
    {
        return;
    }

    motor_get_data(&motor);
    imu_get_data(&imu);

    v = 0.0f;
    if (motor.online)
    {
        /* 前进时左轮为正、右轮为负，取 0.5×(L-R) 得到前进速度 */
        v = 0.5f * ((float)motor.left_speed - (float)motor.right_speed) * SPEED_RPM_TO_MMS;
    }

    g_ins.speed = v;
    g_ins.yaw = imu.yaw;

    now = system_getval_ms();
    dt_ms = (uint32_t)(now - g_last_ms);
    g_last_ms = now;

    if (dt_ms == 0)
    {
        return;
    }

    if (!imu.ready)
    {
        return;
    }

    if (dt_ms > INS_DT_MAX_MS)
    {
        dt_ms = INS_DT_MAX_MS;
    }

    yaw_rad = imu.yaw * INS_DEG_TO_RAD;
    dt = (float)dt_ms * 0.001f;

    g_ins.x += v * cosf(yaw_rad) * dt;
    g_ins.y += v * sinf(yaw_rad) * dt;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取惯导数据
// 参数说明     out         输出结构体指针，不能为 NULL
// 返回参数     void
// 使用示例     ins_data_t d; ins_get_data(&d);
// 备注信息     拷贝 RAM 中的位置、速度、yaw 快照，供菜单显示和后续目标点导航使用。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void ins_get_data(ins_data_t *out)
{
    if (out == NULL)
    {
        return;
    }

    *out = g_ins;
}