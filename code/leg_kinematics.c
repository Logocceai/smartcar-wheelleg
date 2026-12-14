/*
 * leg_kinematics.c
 *
 * 五连杆腿前后偏移：x 到四路舵机逻辑角。
 * 逆解公式来自学长 connecting_rod.c；这里只取 x 变化的增量，
 * 避免各腿舵机安装零位不同（尤其 LB）导致绝对角错位。
 */

#include "leg_kinematics.h"
#include "servo.h"
#include <math.h>

#define LEG_KIN_PI              (3.14159265f)

static float s_inv0[LEG_KIN_COUNT];     // x=0 时四路逆解角
static float s_angle[LEG_KIN_COUNT];    // 当前四路逻辑角
static float s_x_target;                 // 目标 x，单位 mm
static float s_x_out;                    // 平滑后的实际输出 x，单位 mm

// 逆解角到逻辑角的符号：logical 增量 = dir * inv 增量。
// 直接引用 servo 的物理安装方向，不单独维护符号表。
static const float s_sign[LEG_KIN_COUNT] = {
    (float)SERVO_DIR_LF, (float)SERVO_DIR_RF,
    (float)SERVO_DIR_LB, (float)SERVO_DIR_RB
};

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     余弦定理求夹角
// 参数说明     a           角的一边
// 参数说明     b           角的另一边
// 参数说明     c           对边
// 返回参数     float       夹角，单位度
// 使用示例     内部使用
// 备注信息     与学长 cos_perform 相同，额外把余弦值夹到 -1~1，防止 acos 出 NaN。
// 实现来源     学长 connecting_rod.c 的 cos_perform + 域内夹取（自写）
//-------------------------------------------------------------------------------------------------------------------
static float leg_cos_angle(float a, float b, float c)
{
    float t = (a * a + b * b - c * c) / (2.0f * a * b);

    if (t > 1.0f)
    {
        t = 1.0f;
    }
    else if (t < -1.0f)
    {
        t = -1.0f;
    }

    return acosf(t) * 180.0f / LEG_KIN_PI;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     右腿逆解
// 参数说明     x           腿端前后偏移，单位 cm
// 参数说明     front       输出右前舵机角
// 参数说明     back        输出右后舵机角
// 返回参数     void
// 使用示例     内部使用
// 备注信息     与学长 transform_xy_right 相同：机架半长 1.9、舵机臂 6.0、连杆 9.0。
// 实现来源     学长 connecting_rod.c 的 transform_xy_right
//-------------------------------------------------------------------------------------------------------------------
static void leg_inv_right(float x, float *front, float *back)
{
    float l1 = sqrtf(x * x + LEG_KIN_Y * LEG_KIN_Y);
    float l2 = sqrtf((x - LEG_KIN_HALF_BASE) * (x - LEG_KIN_HALF_BASE)
                     + LEG_KIN_Y * LEG_KIN_Y);
    float l3 = sqrtf((x + LEG_KIN_HALF_BASE) * (x + LEG_KIN_HALF_BASE)
                     + LEG_KIN_Y * LEG_KIN_Y);
    float a1 = leg_cos_angle(LEG_KIN_HALF_BASE, l2, l1);
    float a2 = leg_cos_angle(l2, LEG_KIN_ARM, LEG_KIN_ROD);
    float a3 = leg_cos_angle(LEG_KIN_HALF_BASE, l3, l1);
    float a4 = leg_cos_angle(l3, LEG_KIN_ARM, LEG_KIN_ROD);

    *front = a1 + a2 - 90.0f;
    *back  = 270.0f - a3 - a4;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     左腿逆解
// 参数说明     x           腿端前后偏移，单位 cm
// 参数说明     front       输出左前舵机角
// 参数说明     back        输出左后舵机角
// 返回参数     void
// 使用示例     内部使用
// 备注信息     左侧是右侧的镜像：front/back 各取 180 度补角。
// 实现来源     学长 transform_xy_left 的镜像关系（自写简化）
//-------------------------------------------------------------------------------------------------------------------
static void leg_inv_left(float x, float *front, float *back)
{
    float right_front;
    float right_back;

    leg_inv_right(x, &right_front, &right_back);

    *front = 180.0f - right_front;
    *back  = 180.0f - right_back;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     腿逆解初始化
// 参数说明     void
// 返回参数     void
// 使用示例     servo_init() 之后调用 leg_kinematics_init();
// 备注信息     只缓存 x=0 时的四路逆解角，不调用 servo_set_all，上电腿姿不变。
// 实现来源     混合：leg_inv_left / leg_inv_right（自写）+ 缓存（自写）
//-------------------------------------------------------------------------------------------------------------------
void leg_kinematics_init(void)
{
    uint8_t i;

    leg_inv_left(0.0f, &s_inv0[LEG_KIN_LF], &s_inv0[LEG_KIN_LB]);
    leg_inv_right(0.0f, &s_inv0[LEG_KIN_RF], &s_inv0[LEG_KIN_RB]);

    s_x_target = 0.0f;
    s_x_out = 0.0f;

    for (i = 0; i < LEG_KIN_COUNT; i++)
    {
        s_angle[i] = LEG_KIN_BASE_ANGLE;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置腿端前后偏移目标
// 参数说明     x           前后偏移目标，单位 mm，内部限幅 ±LEG_KIN_X_LIMIT
// 返回参数     void
// 使用示例     leg_kinematics_set_x(5.0f);
// 备注信息     只更新 s_x_target，不立即下发；实际下发由 5ms poll 平滑逼近。
// 实现来源     自写：目标限幅
//-------------------------------------------------------------------------------------------------------------------
void leg_kinematics_set_x(float x)
{
    if (x > LEG_KIN_X_LIMIT)
    {
        x = LEG_KIN_X_LIMIT;
    }
    else if (x < -LEG_KIN_X_LIMIT)
    {
        x = -LEG_KIN_X_LIMIT;
    }

    s_x_target = x;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     腿目标 5ms 平滑下发
// 参数说明     void
// 返回参数     void
// 使用示例     主循环每 5ms 调用 leg_kinematics_poll();
// 备注信息     s_x_out 每 5ms 向 s_x_target 靠近 10%，再计算逆解、夹逻辑角并下发；
//              等效时间常数约 50ms，和学长 servo_set_01 的 alpha=0.1 一致。
// 实现来源     混合：学长 servo_set_01 的一阶低通思路（自写）+ 逆解（自写）
//-------------------------------------------------------------------------------------------------------------------
void leg_kinematics_poll(void)
{
    float inv[LEG_KIN_COUNT];
    float angle;
    uint8_t i;

    s_x_out += LEG_KIN_SMOOTH_ALPHA * (s_x_target - s_x_out);

    if (fabsf(s_x_target - s_x_out) < 0.001f)
    {
        s_x_out = s_x_target;
    }

    /* 逆解公式以 cm 为单位，这里把平滑后的 mm 换成 cm */
    leg_inv_left(s_x_out / 10.0f, &inv[LEG_KIN_LF], &inv[LEG_KIN_LB]);
    leg_inv_right(s_x_out / 10.0f, &inv[LEG_KIN_RF], &inv[LEG_KIN_RB]);

    for (i = 0; i < LEG_KIN_COUNT; i++)
    {
        angle = LEG_KIN_BASE_ANGLE + s_sign[i] * (inv[i] - s_inv0[i]);

        if (angle < SERVO_LOGICAL_MIN)
        {
            angle = SERVO_LOGICAL_MIN;
        }
        else if (angle > SERVO_LOGICAL_MAX)
        {
            angle = SERVO_LOGICAL_MAX;
        }

        s_angle[i] = angle;
    }

    servo_set_all(s_angle[LEG_KIN_LF], s_angle[LEG_KIN_RF],
                  s_angle[LEG_KIN_LB], s_angle[LEG_KIN_RB]);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取当前腿端偏移
// 参数说明     void
// 返回参数     float       当前 x，单位 mm
// 使用示例     float x = leg_kinematics_get_x();
// 备注信息     返回限幅后的值，供 LegMotion 页显示。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
float leg_kinematics_get_x(void)
{
    return s_x_target;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取四路逻辑角
// 参数说明     out         输出数组，长度 LEG_KIN_COUNT，顺序 LF/RF/LB/RB
// 返回参数     void
// 使用示例     float a[LEG_KIN_COUNT]; leg_kinematics_get_angle(a);
// 备注信息     只拷贝 RAM 中的角度，不触发舵机动作。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void leg_kinematics_get_angle(float out[LEG_KIN_COUNT])
{
    uint8_t i;

    if (out == NULL)
    {
        return;
    }

    for (i = 0; i < LEG_KIN_COUNT; i++)
    {
        out[i] = s_angle[i];
    }
}
