/*
 * balance.c
 *
 * 两轮站立平衡：单环 PD+I，固定腿姿。
 * duty = Dir × [Kp×(pitch-target) + Kd×pitch_rate + Ki×∫(pitch-target)dt]
 */

#include "balance.h"
#include "imu.h"
#include "motor.h"
#include <math.h>
#include <string.h>

#define BALANCE_LEVEL_LIMIT     (15.0f)     // Start 允许的最大倾角误差
#define BALANCE_FALL_ANGLE      (30.0f)     // 跌倒角度阈值
#define BALANCE_FALL_RATE       (300.0f)    // 跌倒角速度阈值
#define BALANCE_TARGET_DEFAULT  (0.0f)
#define BALANCE_KP_DEFAULT      (240.0f)
#define BALANCE_KD_DEFAULT      (10.0f)
#define BALANCE_KI_DEFAULT      (0.0f)
#define BALANCE_DT              (0.005f)    // 平衡调度周期 5ms
#define BALANCE_I_ANGLE_LIMIT   (10.0f)     // |误差| 超过该角度时清积分
#define BALANCE_LEG_DEFAULT     (75.0f)
#define BALANCE_DUTY_DEFAULT    (2000)
#define BALANCE_DIR_DEFAULT     (1)

// DFlash page 3 的平衡参数结构：全部 32 位，避免编译器 padding 影响长度/校验
#define BALANCE_SETTINGS_WORDS  (9)

typedef struct
{
    uint32_t magic;
    int32_t target_x10;     // 目标角 ×10
    int32_t kp_x10;         // Kp ×10
    int32_t kd_x10;         // Kd ×10
    int32_t ki_x10;         // Ki ×10
    int32_t leg_angle_x10;  // 腿角 ×10
    int32_t duty_max;
    int32_t dir;
    uint32_t check;
} balance_settings_t;

static balance_param_t g_param;
static balance_status_t g_balance;
static balance_settings_t g_settings;
static float g_integral;    // 俯仰误差积分，deg*s

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算平衡参数校验值
// 参数说明     settings    平衡参数结构体指针
// 返回参数     uint32_t    校验值
// 使用示例     内部使用
// 备注信息     按字节累加 magic 和参数，不包含最后的 check。
// 实现来源     自写：与 settings_checksum 同思路
//-------------------------------------------------------------------------------------------------------------------
static uint32_t balance_checksum(const balance_settings_t *settings)
{
    const uint32_t *p = (const uint32_t *)settings;
    uint32_t sum = 0;
    uint8_t i;

    for (i = 0; i < (BALANCE_SETTINGS_WORDS - 1); i++)
    {
        sum = (sum << 1) + p[i];
    }

    return sum;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     平衡参数限幅
// 参数说明     param       参数结构体指针
// 返回参数     void
// 使用示例     内部使用
// 备注信息     Target/Kp/Kd/Ki/LegAngle/DutyMax/Dir 都夹到允许范围，
//              防止菜单误输入或 Flash 数据异常导致控制发散。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static void balance_param_clamp(balance_param_t *param)
{
    if (param->target < -30.0f)
    {
        param->target = -30.0f;
    }
    else if (param->target > 30.0f)
    {
        param->target = 30.0f;
    }

    if (param->kp < 0.0f)
    {
        param->kp = 0.0f;
    }
    else if (param->kp > 500.0f)
    {
        param->kp = 500.0f;
    }

    if (param->kd < 0.0f)
    {
        param->kd = 0.0f;
    }
    else if (param->kd > 100.0f)
    {
        param->kd = 100.0f;
    }

    if (param->ki < 0.0f)
    {
        param->ki = 0.0f;
    }
    else if (param->ki > 200.0f)
    {
        param->ki = 200.0f;
    }

    if (param->leg_angle < 20.0f)
    {
        param->leg_angle = 20.0f;
    }
    else if (param->leg_angle > 110.0f)
    {
        param->leg_angle = 110.0f;
    }

    if (param->duty_max < 500)
    {
        param->duty_max = 500;
    }
    else if (param->duty_max > 5000)
    {
        param->duty_max = 5000;
    }

    param->dir = (param->dir >= 0) ? 1 : -1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从 DFlash 加载平衡参数
// 参数说明     void
// 返回参数     void
// 使用示例     balance_init() 内部调用
// 备注信息     读取 page 3 并校验；无效时用默认值 Target=0、Kp=240、Kd=10、Ki=0、
//              LegAngle=75、DutyMax=2000、Dir=+1。
// 实现来源     混合：flash_read_page（逐飞库）+ 校验与默认值（自写）
//-------------------------------------------------------------------------------------------------------------------
static void balance_load(void)
{
    g_balance.loaded = 0;

    flash_read_page(0, BALANCE_PAGE, (uint32 *)&g_settings, BALANCE_SETTINGS_WORDS);

    if ((g_settings.magic != BALANCE_MAGIC)
        || (g_settings.check != balance_checksum(&g_settings)))
    {
        g_param.target = BALANCE_TARGET_DEFAULT;
        g_param.kp = BALANCE_KP_DEFAULT;
        g_param.kd = BALANCE_KD_DEFAULT;
        g_param.ki = BALANCE_KI_DEFAULT;
        g_param.leg_angle = BALANCE_LEG_DEFAULT;
        g_param.duty_max = BALANCE_DUTY_DEFAULT;
        g_param.dir = BALANCE_DIR_DEFAULT;
        return;
    }

    g_balance.loaded = 1;

    g_param.target = (float)g_settings.target_x10 / 10.0f;
    g_param.kp = (float)g_settings.kp_x10 / 10.0f;
    g_param.kd = (float)g_settings.kd_x10 / 10.0f;
    g_param.ki = (float)g_settings.ki_x10 / 10.0f;
    g_param.leg_angle = (float)g_settings.leg_angle_x10 / 10.0f;
    g_param.duty_max = (int16_t)g_settings.duty_max;
    g_param.dir = (int8_t)g_settings.dir;

    balance_param_clamp(&g_param);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     平衡初始化
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 中 servo_init() 之后调用
// 备注信息     从 DFlash page 3 加载参数，清运行状态，确保电机目标为 0。
//              不改变舵机角度；腿姿由进入 Control 页时应用。
// 实现来源     混合：balance_load / motor_set_duty（自写/自写电机模块）
//-------------------------------------------------------------------------------------------------------------------
void balance_init(void)
{
    balance_load();

    g_balance.enabled = 0;
    g_balance.fault = 0;
    g_balance.warn = 0;
    g_balance.pitch = 0.0f;
    g_balance.rate = 0.0f;
    g_balance.duty = 0;
    g_balance.integral = 0.0f;
    g_integral = 0.0f;

    motor_set_duty(0, 0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动平衡
// 参数说明     void
// 返回参数     uint8_t     0=成功，1=IMU 未就绪，2=电机离线，3=未放平
// 使用示例     Control → Start 调用
// 备注信息     只使能 PD，不改变舵机角度；要求 |pitch-target| ≤ 15°，
//              防止车已经倒下时启动。成功后清 fault 并把电机目标归零。
// 实现来源     混合：imu_get_data / motor_get_data / motor_set_duty（自写/自写电机模块）
//-------------------------------------------------------------------------------------------------------------------
uint8_t balance_start(void)
{
    imu_data_t imu;
    motor_data_t motor;

    g_balance.warn = 0;
    motor_set_duty(0, 0);
    g_balance.duty = 0;
    g_balance.integral = 0.0f;
    g_integral = 0.0f;              /* 每次 Start 先清积分，失败也不留旧值 */

    imu_get_data(&imu);
    motor_get_data(&motor);

    g_balance.pitch = imu.pitch;
    g_balance.rate = imu.pitch_rate;

    if (!imu.ready)
    {
        g_balance.enabled = 0;
        g_balance.fault = 1;
        return 1;
    }

    if (!motor.online)
    {
        g_balance.enabled = 0;
        g_balance.fault = 2;
        return 2;
    }

    if (fabsf(imu.pitch - g_param.target) > BALANCE_LEVEL_LIMIT)
    {
        g_balance.enabled = 0;
        g_balance.fault = 3;
        return 3;
    }

    g_balance.enabled = 1;
    g_balance.fault = 0;
    g_balance.pitch = imu.pitch;
    g_balance.rate = imu.pitch_rate;
    g_balance.duty = 0;

    motor_set_duty(0, 0);
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停止平衡
// 参数说明     void
// 返回参数     void
// 使用示例     Control → Stop / 退出 Control 页调用
// 备注信息     清运行标志和 fault，占空比归零；舵机保持当前角度。
// 实现来源     混合：motor_set_duty（自写电机模块）+ 状态清零（自写）
//-------------------------------------------------------------------------------------------------------------------
void balance_stop(void)
{
    g_balance.enabled = 0;
    g_balance.fault = 0;
    g_balance.warn = 0;
    g_balance.duty = 0;
    g_balance.integral = 0.0f;
    g_integral = 0.0f;

    motor_set_duty(0, 0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     平衡 5 ms 调度
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 主循环每 5 ms 调用
// 备注信息     读取最新 IMU 快照，检查 IMU/跌倒，计算 PD+I 并限幅。
//              跌倒、IMU 失效会立即 stop 并置 fault；速度帧超时只置 warn，
//              不停机（驱动板低速时可能停发速度帧）。
// 实现来源     混合：imu_get_data / motor_get_data / motor_set_duty（自写）
//              + PD+I 与保护（自写）
//-------------------------------------------------------------------------------------------------------------------
void balance_poll(void)
{
    imu_data_t imu;
    motor_data_t motor;
    float error;
    float duty_pd;
    float duty;
    float i_limit;

    if (!g_balance.enabled)
    {
        return;
    }

    imu_get_data(&imu);
    motor_get_data(&motor);

    if (!imu.ready)
    {
        balance_stop();
        g_balance.fault = 1;
        return;
    }

    /* 速度帧超时只置警告：驱动板可能低速时停发速度帧，不能据此停轮 */
    g_balance.warn = motor.online ? 0 : 1;

    if ((fabsf(imu.pitch - g_param.target) > BALANCE_FALL_ANGLE)
        || (fabsf(imu.pitch_rate) > BALANCE_FALL_RATE))
    {
        balance_stop();
        g_balance.fault = 4;
        return;
    }

    error = imu.pitch - g_param.target;
    duty_pd = g_param.kp * error + g_param.kd * imu.pitch_rate;
    duty = (float)g_param.dir * (duty_pd + g_param.ki * g_integral);

    if (fabsf(error) > BALANCE_I_ANGLE_LIMIT)
    {
        g_integral = 0.0f;
    }
    else if ((g_param.ki > 0.001f) && (fabsf(duty) < (float)g_param.duty_max))
    {
        g_integral += error * BALANCE_DT;
        i_limit = (float)g_param.duty_max / g_param.ki;

        if (g_integral > i_limit)
        {
            g_integral = i_limit;
        }
        else if (g_integral < -i_limit)
        {
            g_integral = -i_limit;
        }

        duty = (float)g_param.dir * (duty_pd + g_param.ki * g_integral);
    }

    g_balance.integral = g_integral;

    if (duty > (float)g_param.duty_max)
    {
        duty = (float)g_param.duty_max;
    }
    else if (duty < -(float)g_param.duty_max)
    {
        duty = -(float)g_param.duty_max;
    }

    g_balance.pitch = imu.pitch;
    g_balance.rate = imu.pitch_rate;
    g_balance.duty = (int16_t)duty;

    motor_set_duty(g_balance.duty, g_balance.duty);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取平衡状态快照
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     balance_status_t st; balance_get_status(&st);
// 备注信息     供 Control 列表/Status 页显示。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void balance_get_status(balance_status_t *out)
{
    if (out == NULL)
    {
        return;
    }

    *out = g_balance;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取平衡参数
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     balance_param_t p; balance_get_param(&p);
// 备注信息     返回 RAM 中的当前参数；修改后需 balance_set_param / balance_save。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void balance_get_param(balance_param_t *out)
{
    if (out == NULL)
    {
        return;
    }

    *out = g_param;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置平衡参数（只改 RAM）
// 参数说明     param       参数结构体指针
// 返回参数     void
// 使用示例     balance_set_param(&p);
// 备注信息     自动限幅；LegAngle 不会立即作用到舵机，进入 Control 页时才应用。
//              运行中修改 Kp/Kd/Target/Dir/DutyMax 会在下一次 balance_poll 生效。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void balance_set_param(const balance_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    if ((param->target != g_param.target) || (param->ki != g_param.ki))
    {
        g_integral = 0.0f;
        g_balance.integral = 0.0f;
    }

    g_param = *param;
    balance_param_clamp(&g_param);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     保存平衡参数到 DFlash
// 参数说明     void
// 返回参数     uint8_t     0=完成
// 使用示例     Control Param 页 KEY4 调用
// 备注信息     擦除 page 3 并写 10 个 uint32；写后回读校验，
//              校验失败返回 1。耗时几十毫秒，只在主循环调用。
// 实现来源     混合：flash_erase_page / flash_write_page / flash_read_page（逐飞库）
//              + 打包与校验（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t balance_save(void)
{
    memset(&g_settings, 0, sizeof(g_settings));

    g_settings.magic = BALANCE_MAGIC;
    g_settings.target_x10 = (int32_t)(g_param.target * 10.0f
                                      + ((g_param.target >= 0.0f) ? 0.5f : -0.5f));
    g_settings.kp_x10 = (int32_t)(g_param.kp * 10.0f + 0.5f);
    g_settings.kd_x10 = (int32_t)(g_param.kd * 10.0f + 0.5f);
    g_settings.ki_x10 = (int32_t)(g_param.ki * 10.0f + 0.5f);
    g_settings.leg_angle_x10 = (int32_t)(g_param.leg_angle * 10.0f + 0.5f);
    g_settings.duty_max = (int32_t)g_param.duty_max;
    g_settings.dir = (int32_t)g_param.dir;
    g_settings.check = balance_checksum(&g_settings);

    flash_erase_page(0, BALANCE_PAGE);
    flash_write_page(0, BALANCE_PAGE, (const uint32 *)&g_settings, BALANCE_SETTINGS_WORDS);

    {
        balance_settings_t verify;
        flash_read_page(0, BALANCE_PAGE, (uint32 *)&verify, BALANCE_SETTINGS_WORDS);
        if ((verify.magic != BALANCE_MAGIC)
            || (verify.check != balance_checksum(&verify)))
        {
            return 1;
        }
    }

    return 0;
}
