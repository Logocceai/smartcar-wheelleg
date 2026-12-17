/*
 * speed_control.c
 *
 * 直线前进速度环：目标 RPM -> PID -> 腿端 x -> 五连杆腿。
 * 速度环只动腿，平衡环仍只动轮。
 */

#include "speed_control.h"
#include "balance.h"
#include "motor.h"
#include "leg_kinematics.h"
#include <math.h>
#include <string.h>

#define SPEED_DT                (0.02f)     // 速度环周期 20ms
#define SPEED_DIV               (4)         // 5ms x 4 = 20ms
#define SPEED_SETTINGS_WORDS    (7)         // magic + 5 参数 + check

typedef struct
{
    uint32_t magic;
    int32_t target_x10;     // 目标 RPM ×10
    int32_t kp_x1000;       // Kp ×1000
    int32_t ki_x1000;       // Ki ×1000
    int32_t kd_x1000;       // Kd ×1000
    int32_t out_rate_x10;   // out_rate ×10
    uint32_t check;
} speed_settings_t;

static speed_settings_t g_settings;

static speed_control_param_t g_param;
static speed_control_status_t g_status;
static float g_integral;        // RPM*s
static float g_last_error;      // 上一周期误差，用于 D
static float g_out_last;        // 上一周期输出，用于变化率限制
static float g_run_target_rpm;  // 本次运行目标速度，RPM，可被导航临时改为 0
static uint8_t g_div;           // 5ms 分频计数

static void speed_control_load(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     速度环参数限幅
// 参数说明     param       参数结构体指针
// 返回参数     void
// 使用示例     内部使用
// 备注信息     Target/Kp/Ki/Kd/out_rate 都夹到允许范围，防止菜单误输入导致发散。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static void speed_control_clamp_param(speed_control_param_t *param)
{
    if (param->target_rpm < 0.0f)
    {
        param->target_rpm = 0.0f;
    }

    if (param->kp < 0.0f)
    {
        param->kp = 0.0f;
    }
    else if (param->kp > 50.0f)
    {
        param->kp = 50.0f;
    }

    if (param->ki < 0.0f)
    {
        param->ki = 0.0f;
    }
    else if (param->ki > 200.0f)
    {
        param->ki = 200.0f;
    }

    if (param->kd < 0.0f)
    {
        param->kd = 0.0f;
    }
    else if (param->kd > 50.0f)
    {
        param->kd = 50.0f;
    }

    if (param->out_rate < 0.0f)
    {
        param->out_rate = 0.0f;
    }
    else if (param->out_rate > SPEED_OUT_RATE_LIMIT)
    {
        param->out_rate = SPEED_OUT_RATE_LIMIT;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算速度参数校验值
// 参数说明     settings    速度参数结构体指针
// 返回参数     uint32_t    校验值
// 使用示例     内部使用
// 备注信息     按字移位累加，不包含最后的 check。
// 实现来源     自写：与 balance_checksum 同思路
//-------------------------------------------------------------------------------------------------------------------
static uint32_t speed_control_checksum(const speed_settings_t *settings)
{
    const uint32_t *p = (const uint32_t *)settings;
    uint32_t sum = 0;
    uint8_t i;

    for (i = 0; i < (SPEED_SETTINGS_WORDS - 1); i++)
    {
        sum = (sum << 1) + p[i];
    }

    return sum;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从 DFlash 加载速度参数
// 参数说明     void
// 返回参数     void
// 使用示例     speed_control_init() 内部调用
// 备注信息     读取 page 4 并校验；无效时用默认值 Target=10、Kp=0.01、Ki=0、Kd=0、OutRate=20。
// 实现来源     混合：flash_read_page（逐飞库）+ 校验与默认值（自写）
//-------------------------------------------------------------------------------------------------------------------
static void speed_control_load(void)
{
    flash_read_page(0, SPEED_PAGE, (uint32 *)&g_settings, SPEED_SETTINGS_WORDS);

    if ((g_settings.magic != SPEED_MAGIC)
        || (g_settings.check != speed_control_checksum(&g_settings)))
    {
        g_param.target_rpm = SPEED_TARGET_DEFAULT;
        g_param.kp = SPEED_KP_DEFAULT;
        g_param.ki = SPEED_KI_DEFAULT;
        g_param.kd = SPEED_KD_DEFAULT;
        g_param.out_rate = SPEED_OUT_RATE_DEFAULT;
        return;
    }

    g_param.target_rpm = (float)g_settings.target_x10 / 10.0f;
    g_param.kp = (float)g_settings.kp_x1000 / 1000.0f;
    g_param.ki = (float)g_settings.ki_x1000 / 1000.0f;
    g_param.kd = (float)g_settings.kd_x1000 / 1000.0f;
    g_param.out_rate = (float)g_settings.out_rate_x10 / 10.0f;

    speed_control_clamp_param(&g_param);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     速度环初始化
// 参数说明     void
// 返回参数     void
// 使用示例     balance_init() 之后调用 speed_control_init();
// 备注信息     从 DFlash page 4 加载参数，清运行状态，不启动、不动腿。
// 实现来源     混合：speed_control_load（自写）+ 状态清零（自写）
//-------------------------------------------------------------------------------------------------------------------
void speed_control_init(void)
{
    speed_control_load();

    g_status.enabled = 0;
    g_status.running = 0;
    g_status.stop_reason = SPEED_STOP_NONE;
    g_status.target = g_param.target_rpm;
    g_status.actual = 0.0f;
    g_status.out = 0.0f;
    g_status.x = 0.0f;
    g_status.integral = 0.0f;

    g_integral = 0.0f;
    g_last_error = 0.0f;
    g_out_last = 0.0f;
    g_run_target_rpm = g_param.target_rpm;
    g_div = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动速度环
// 参数说明     void
// 返回参数     uint8_t     0=成功，1=平衡未使能，2=电机离线
// 使用示例     Control -> Forward 在 balance_start 成功后调用
// 备注信息     平衡未运行或电机离线时拒绝启动；成功后清积分，x 归 0。
// 实现来源     混合：balance_get_status / motor_get_data / leg_kinematics_set_x（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t speed_control_start(void)
{
    balance_status_t bst;
    motor_data_t motor;

    balance_get_status(&bst);
    if (!bst.enabled)
    {
        g_status.stop_reason = SPEED_STOP_START_FAIL;
        return 1;
    }

    motor_get_data(&motor);
    if (!motor.online)
    {
        g_status.stop_reason = SPEED_STOP_START_FAIL;
        return 2;
    }

    g_integral = 0.0f;
    g_last_error = 0.0f;
    g_out_last = 0.0f;
    g_run_target_rpm = g_param.target_rpm;
    g_div = 0;

    g_status.enabled = 1;
    g_status.running = 1;
    g_status.stop_reason = SPEED_STOP_NONE;
    g_status.target = g_run_target_rpm;
    g_status.actual = 0.0f;
    g_status.out = 0.0f;
    g_status.x = 0.0f;
    g_status.integral = 0.0f;

    leg_kinematics_set_x(0.0f);
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停止速度环
// 参数说明     void
// 返回参数     void
// 使用示例     Control -> Stop、退出 Control、平衡停止时调用
// 备注信息     清积分和输出，x 归 0，腿回到 75 度基准；不改变平衡状态。
// 实现来源     混合：leg_kinematics_set_x（自写）+ 状态清零（自写）
//-------------------------------------------------------------------------------------------------------------------
void speed_control_stop_with_reason(uint8_t reason)
{
    g_status.enabled = 0;
    g_status.running = 0;
    g_status.stop_reason = reason;
    g_status.out = 0.0f;
    g_status.x = 0.0f;
    g_status.integral = 0.0f;

    g_integral = 0.0f;
    g_last_error = 0.0f;
    g_out_last = 0.0f;
    g_div = 0;

    leg_kinematics_set_x(0.0f);
}

void speed_control_stop(void)
{
    speed_control_stop_with_reason(SPEED_STOP_USER);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     速度环 20ms 调度
// 参数说明     void
// 返回参数     void
// 使用示例     主循环每 5ms 调用 speed_control_poll();
// 备注信息     4 分频后计算实际速度、PID、限幅并下发 x；
//              平衡停止或电机离线时自动 stop。
//              输出 x = -out：目标速度正=前进，倒立摆需要车身前倾，腿端 x 取负。
// 实现来源     混合：balance_get_status / motor_get_data（自写）
//              + PID 与限幅（自写）+ leg_kinematics_set_x（自写）
//-------------------------------------------------------------------------------------------------------------------
void speed_control_poll(void)
{
    balance_status_t bst;
    motor_data_t motor;
    float error;
    float out;
    float i_limit;

    if (!g_status.enabled)
    {
        return;
    }

    g_div++;
    if (g_div < SPEED_DIV)
    {
        return;
    }
    g_div = 0;

    balance_get_status(&bst);
    if (!bst.enabled)
    {
        if (bst.fault == 1)
        {
            speed_control_stop_with_reason(SPEED_STOP_BAL_IMU);
        }
        else if (bst.fault == 4)
        {
            speed_control_stop_with_reason(SPEED_STOP_BAL_FALL);
        }
        else
        {
            speed_control_stop_with_reason(SPEED_STOP_BALANCE);
        }
        return;
    }

    motor_get_data(&motor);
    /* 调试：低速时驱动板可能停发速度帧，暂时不因 online 丢失停速度环
    if (!motor.online)
    {
        speed_control_stop_with_reason(SPEED_STOP_MOTOR);
        return;
    }
    */

    /* 驱动板回传方向：前进时左轮为正、右轮为负，所以取 L-R */
    g_status.running = 1;
    g_status.stop_reason = SPEED_STOP_NONE;
    g_status.actual = 0.5f * ((float)motor.left_speed - (float)motor.right_speed);
    g_status.target = g_run_target_rpm;

    error = g_run_target_rpm - g_status.actual;

    if (g_param.ki > 0.001f)
    {
        g_integral += error * SPEED_DT;
        i_limit = SPEED_X_LIMIT / g_param.ki;

        if (g_integral > i_limit)
        {
            g_integral = i_limit;
        }
        else if (g_integral < -i_limit)
        {
            g_integral = -i_limit;
        }
    }
    else
    {
        g_integral = 0.0f;
    }

    out = g_param.kp * error
          + g_param.ki * g_integral
          + g_param.kd * (error - g_last_error) / SPEED_DT;
    g_last_error = error;

    /* 输出饱和时清积分，防止积分越积越大 */
    if ((out > SPEED_X_LIMIT) || (out < -SPEED_X_LIMIT))
    {
        g_integral = 0.0f;
    }

    /* 输出变化率限制：每 20ms 最多变化 out_rate * 0.02 mm */
    if (g_param.out_rate > 0.001f)
    {
        float max_delta = g_param.out_rate * SPEED_DT;
        float delta = out - g_out_last;

        if (delta > max_delta)
        {
            delta = max_delta;
        }
        else if (delta < -max_delta)
        {
            delta = -max_delta;
        }

        out = g_out_last + delta;
    }

    g_out_last = out;

    if (out > SPEED_X_LIMIT)
    {
        out = SPEED_X_LIMIT;
    }
    else if (out < -SPEED_X_LIMIT)
    {
        out = -SPEED_X_LIMIT;
    }

    g_status.out = out;
    g_status.x = -out;          /* 前进为正，腿端 x 取负 */
    g_status.integral = g_integral;

    leg_kinematics_set_x(g_status.x);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取速度环参数
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     speed_control_param_t p; speed_control_get_param(&p);
// 备注信息     返回 RAM 中的当前参数。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void speed_control_set_target_rpm(float target_rpm)
{
    if (target_rpm < 0.0f)
    {
        target_rpm = 0.0f;
    }

    if (target_rpm != g_run_target_rpm)
    {
        g_integral = 0.0f;
        g_last_error = 0.0f;
        g_status.integral = 0.0f;
    }

    g_run_target_rpm = target_rpm;
}

void speed_control_get_param(speed_control_param_t *out)
{
    if (out == NULL)
    {
        return;
    }

    *out = g_param;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置速度环参数（只改 RAM）
// 参数说明     param       参数结构体指针
// 返回参数     void
// 使用示例     speed_control_set_param(&p);
// 备注信息     自动限幅；目标或 Ki 变化时清积分。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void speed_control_set_param(const speed_control_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    if ((param->target_rpm != g_param.target_rpm) || (param->ki != g_param.ki))
    {
        g_integral = 0.0f;
        g_last_error = 0.0f;
        g_status.integral = 0.0f;
    }

    if (param->target_rpm != g_param.target_rpm)
    {
        g_run_target_rpm = param->target_rpm;
    }

    g_param = *param;
    speed_control_clamp_param(&g_param);

    if (g_param.target_rpm != g_run_target_rpm)
    {
        g_run_target_rpm = g_param.target_rpm;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     保存速度环参数到 DFlash
// 参数说明     void
// 返回参数     uint8_t     0=完成，1=回读校验失败
// 使用示例     Speed Param 页 KEY4 调用
// 备注信息     擦除 page 4 并写 7 个 uint32；写后回读校验，失败返回 1。
//              耗时几十毫秒，只在主循环调用。
// 实现来源     混合：flash_erase_page / flash_write_page / flash_read_page（逐飞库）
//              + 打包与校验（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t speed_control_save(void)
{
    memset(&g_settings, 0, sizeof(g_settings));

    g_settings.magic = SPEED_MAGIC;
    g_settings.target_x10 = (int32_t)(g_param.target_rpm * 10.0f + 0.5f);
    g_settings.kp_x1000 = (int32_t)(g_param.kp * 1000.0f + 0.5f);
    g_settings.ki_x1000 = (int32_t)(g_param.ki * 1000.0f + 0.5f);
    g_settings.kd_x1000 = (int32_t)(g_param.kd * 1000.0f + 0.5f);
    g_settings.out_rate_x10 = (int32_t)(g_param.out_rate * 10.0f + 0.5f);
    g_settings.check = speed_control_checksum(&g_settings);

    flash_erase_page(0, SPEED_PAGE);
    flash_write_page(0, SPEED_PAGE, (const uint32 *)&g_settings, SPEED_SETTINGS_WORDS);

    {
        speed_settings_t verify;
        flash_read_page(0, SPEED_PAGE, (uint32 *)&verify, SPEED_SETTINGS_WORDS);
        if ((verify.magic != SPEED_MAGIC)
            || (verify.check != speed_control_checksum(&verify)))
        {
            return 1;
        }
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取速度环状态
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     speed_control_status_t s; speed_control_get_status(&s);
// 备注信息     供 Control Status 页显示。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void speed_control_get_status(speed_control_status_t *out)
{
    if (out == NULL)
    {
        return;
    }

    *out = g_status;
}
