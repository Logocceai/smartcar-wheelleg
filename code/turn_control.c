/*
 * turn_control.c
 *
 * 原地转向控制：双环串级。
 * 外环 yaw 角度 PID（20ms）输出目标偏航角速度；
 * 内环偏航角速度 PID（5ms）输出差速 duty，叠加在平衡环共同 duty 上。
 * turn > 0 为左转：左轮慢、右轮快。
 */

#include "turn_control.h"
#include "balance.h"
#include "imu.h"
#include "motor.h"
#include <string.h>

#define TURN_SETTINGS_WORDS     (12)        // magic + 10 参数 + check
#define TURN_OLD_WORDS          (8)         // 旧单环版本：magic + 6 参数 + check
#define TURN_OLD_MAGIC          (0x54524E35)// "TRN5"

typedef struct
{
    uint32_t magic;
    int32_t target_x10;         // 目标 yaw ×10
    int32_t kp_yaw_x1000;       // 外环 Kp ×1000
    int32_t ki_yaw_x1000;       // 外环 Ki ×1000
    int32_t kd_yaw_x1000;       // 外环 Kd ×1000
    int32_t kp_rate_x1000;      // 内环 Kp ×1000
    int32_t ki_rate_x1000;      // 内环 Ki ×1000
    int32_t kd_rate_x1000;      // 内环 Kd ×1000
    int32_t yaw_rate_max_x10;   // 外环输出限幅 ×10
    int32_t turn_max_x10;       // 内环输出限幅 ×10
    int32_t dir;                // 方向，+1/-1
    uint32_t check;
} turn_settings_t;

typedef struct
{
    uint32_t magic;
    int32_t target_x10;
    int32_t kp_x1000;
    int32_t ki_x1000;
    int32_t kd_x1000;
    int32_t turn_max_x10;
    int32_t dir;
    uint32_t check;
} turn_settings_v1_t;

static turn_settings_t g_settings;
static turn_control_param_t g_param;
static turn_control_status_t g_status;
static float g_integral_yaw;    // 外环积分，deg*s
static float g_integral_rate;   // 内环积分，deg/s*s
static float g_rate_target;     // 外环输出目标偏航角速度，deg/s
static float g_last_rate_error; // 内环上一周期角速度误差
static uint8_t g_div;           // 5ms 分频，4 次为 20ms 外环

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算参数校验值
// 参数说明     words       参数结构体起始字地址
// 参数说明     count       总字数，包含最后的 check
// 返回参数     uint32_t    校验值
// 使用示例     内部使用
// 备注信息     按字移位累加前 count-1 个字，不包含 check。
// 实现来源     自写：与 speed_control_checksum 同思路
//-------------------------------------------------------------------------------------------------------------------
static uint32_t turn_control_checksum(const uint32_t *words, uint8_t count)
{
    uint32_t sum = 0;
    uint8_t i;

    for (i = 0; i < (count - 1); i++)
    {
        sum = (sum << 1) + words[i];
    }

    return sum;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     转向参数限幅
// 参数说明     param       参数结构体指针
// 返回参数     void
// 使用示例     内部使用
// 备注信息     双环增益、目标角、两个限幅和方向都夹到允许范围，防止菜单误输入导致发散。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static void turn_control_clamp_param(turn_control_param_t *param)
{
    if (param->target_yaw < -360.0f)
    {
        param->target_yaw = -360.0f;
    }
    else if (param->target_yaw > 360.0f)
    {
        param->target_yaw = 360.0f;
    }

    if (param->kp_yaw < 0.0f)
    {
        param->kp_yaw = 0.0f;
    }
    else if (param->kp_yaw > 100.0f)
    {
        param->kp_yaw = 100.0f;
    }

    if (param->ki_yaw < 0.0f)
    {
        param->ki_yaw = 0.0f;
    }
    else if (param->ki_yaw > 100.0f)
    {
        param->ki_yaw = 100.0f;
    }

    if (param->kd_yaw < 0.0f)
    {
        param->kd_yaw = 0.0f;
    }
    else if (param->kd_yaw > 100.0f)
    {
        param->kd_yaw = 100.0f;
    }

    if (param->kp_rate < 0.0f)
    {
        param->kp_rate = 0.0f;
    }
    else if (param->kp_rate > 100.0f)
    {
        param->kp_rate = 100.0f;
    }

    if (param->ki_rate < 0.0f)
    {
        param->ki_rate = 0.0f;
    }
    else if (param->ki_rate > 100.0f)
    {
        param->ki_rate = 100.0f;
    }

    if (param->kd_rate < 0.0f)
    {
        param->kd_rate = 0.0f;
    }
    else if (param->kd_rate > 100.0f)
    {
        param->kd_rate = 100.0f;
    }

    if (param->yaw_rate_max < 0.0f)
    {
        param->yaw_rate_max = 0.0f;
    }
    else if (param->yaw_rate_max > 600.0f)
    {
        param->yaw_rate_max = 600.0f;
    }

    if (param->turn_max < 0.0f)
    {
        param->turn_max = 0.0f;
    }
    else if (param->turn_max > 3000.0f)
    {
        param->turn_max = 3000.0f;
    }

    param->dir = (param->dir >= 0) ? 1 : -1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置默认转向参数
// 参数说明     void
// 返回参数     void
// 使用示例     内部使用
// 备注信息     Flash 无有效参数时使用：所有增益为 0，TurnMax=500、YawRateMax=300。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static void turn_control_defaults(void)
{
    g_param.target_yaw = TURN_TARGET_DEFAULT;
    g_param.kp_yaw = TURN_KP_YAW_DEFAULT;
    g_param.ki_yaw = TURN_KI_YAW_DEFAULT;
    g_param.kd_yaw = TURN_KD_YAW_DEFAULT;
    g_param.kp_rate = TURN_KP_RATE_DEFAULT;
    g_param.ki_rate = TURN_KI_RATE_DEFAULT;
    g_param.kd_rate = TURN_KD_RATE_DEFAULT;
    g_param.yaw_rate_max = TURN_YAW_RATE_MAX_DEFAULT;
    g_param.turn_max = TURN_MAX_DEFAULT;
    g_param.dir = TURN_DIR_DEFAULT;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从 DFlash 加载转向参数
// 参数说明     void
// 返回参数     void
// 使用示例     turn_control_init() 内部调用
// 备注信息     优先读双环格式（TRN6）；无效时尝试读旧单环格式（TRN5）并按
//              Kp_rate≈旧Kd、Kp_yaw≈旧Kp/旧Kd、Ki_yaw≈旧Ki/旧Kd 换算成双环初值；
//              都无效时使用默认值。
// 实现来源     混合：flash_read_page（逐飞库）+ 校验、旧格式兼容与换算（自写）
//-------------------------------------------------------------------------------------------------------------------
static void turn_control_load(void)
{
    turn_settings_v1_t old_settings;
    float old_kp;
    float old_ki;
    float old_kd;

    flash_read_page(0, TURN_PAGE, (uint32 *)&g_settings, TURN_SETTINGS_WORDS);

    if ((g_settings.magic == TURN_MAGIC)
        && (g_settings.check == turn_control_checksum((const uint32_t *)&g_settings,
                                                       TURN_SETTINGS_WORDS)))
    {
        g_param.target_yaw = (float)g_settings.target_x10 / 10.0f;
        g_param.kp_yaw = (float)g_settings.kp_yaw_x1000 / 1000.0f;
        g_param.ki_yaw = (float)g_settings.ki_yaw_x1000 / 1000.0f;
        g_param.kd_yaw = (float)g_settings.kd_yaw_x1000 / 1000.0f;
        g_param.kp_rate = (float)g_settings.kp_rate_x1000 / 1000.0f;
        g_param.ki_rate = (float)g_settings.ki_rate_x1000 / 1000.0f;
        g_param.kd_rate = (float)g_settings.kd_rate_x1000 / 1000.0f;
        g_param.yaw_rate_max = (float)g_settings.yaw_rate_max_x10 / 10.0f;
        g_param.turn_max = (float)g_settings.turn_max_x10 / 10.0f;
        g_param.dir = (int8_t)g_settings.dir;
        turn_control_clamp_param(&g_param);
        return;
    }

    /* 兼容旧单环参数，按 Kp_rate≈旧Kd 换算成双环初值 */
    flash_read_page(0, TURN_PAGE, (uint32 *)&old_settings, TURN_OLD_WORDS);
    if ((old_settings.magic == TURN_OLD_MAGIC)
        && (old_settings.check == turn_control_checksum((const uint32_t *)&old_settings,
                                                         TURN_OLD_WORDS)))
    {
        old_kp = (float)old_settings.kp_x1000 / 1000.0f;
        old_ki = (float)old_settings.ki_x1000 / 1000.0f;
        old_kd = (float)old_settings.kd_x1000 / 1000.0f;

        turn_control_defaults();
        g_param.target_yaw = (float)old_settings.target_x10 / 10.0f;
        g_param.kp_rate = (old_kd > 0.01f) ? old_kd : 1.0f;
        g_param.kp_yaw = old_kp / g_param.kp_rate;
        g_param.ki_yaw = old_ki / g_param.kp_rate;
        g_param.turn_max = (float)old_settings.turn_max_x10 / 10.0f;
        g_param.dir = (int8_t)old_settings.dir;
        turn_control_clamp_param(&g_param);
        return;
    }

    turn_control_defaults();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     转向环初始化
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 中 speed_control_init() 之后调用 turn_control_init();
// 备注信息     从 DFlash page 5 加载参数，清运行状态，不启动、不动电机。
// 实现来源     混合：turn_control_load（自写）+ 状态清零（自写）
//-------------------------------------------------------------------------------------------------------------------
void turn_control_init(void)
{
    turn_control_load();

    g_status.enabled = 0;
    g_status.running = 0;
    g_status.target_yaw = g_param.target_yaw;
    g_status.yaw = 0.0f;
    g_status.yaw_rate = 0.0f;
    g_status.error = 0.0f;
    g_status.rate_target = 0.0f;
    g_status.rate_error = 0.0f;
    g_status.turn = 0.0f;
    g_status.integral_yaw = 0.0f;
    g_status.integral_rate = 0.0f;

    g_integral_yaw = 0.0f;
    g_integral_rate = 0.0f;
    g_rate_target = 0.0f;
    g_last_rate_error = 0.0f;
    g_div = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动转向环
// 参数说明     void
// 返回参数     uint8_t     0=成功，1=平衡未使能，2=IMU 未就绪
// 使用示例     Control -> TurnLoop -> Start 在 balance_start 成功后调用
// 备注信息     启动时调用 imu_yaw_zero() 把当前车头方向设为 0°；
//              清双环积分，外环在第一次 poll 立即计算。
// 实现来源     混合：balance_get_status / imu_get_data / imu_yaw_zero（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t turn_control_start(void)
{
    balance_status_t bst;
    imu_data_t imu;

    balance_get_status(&bst);
    if (!bst.enabled)
    {
        return 1;
    }

    imu_get_data(&imu);
    if (!imu.ready)
    {
        return 2;
    }

    imu_yaw_zero();

    g_integral_yaw = 0.0f;
    g_integral_rate = 0.0f;
    g_rate_target = 0.0f;
    g_last_rate_error = 0.0f;
    g_div = (uint8_t)(TURN_OUTER_DIV - 1);  // 第一次 poll 立即执行外环

    g_status.enabled = 1;
    g_status.running = 1;
    g_status.target_yaw = g_param.target_yaw;
    g_status.yaw = 0.0f;
    g_status.yaw_rate = imu.yaw_rate;
    g_status.error = g_param.target_yaw;
    g_status.rate_target = 0.0f;
    g_status.rate_error = 0.0f;
    g_status.turn = 0.0f;
    g_status.integral_yaw = 0.0f;
    g_status.integral_rate = 0.0f;
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停止转向环
// 参数说明     void
// 返回参数     void
// 使用示例     TurnLoop -> Stop、退出 TurnLoop、平衡停止时调用
// 备注信息     清双环积分和差速输出；不改变平衡状态，不直接写电机占空比。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void turn_control_stop(void)
{
    g_status.enabled = 0;
    g_status.running = 0;
    g_status.turn = 0.0f;
    g_status.rate_target = 0.0f;
    g_status.rate_error = 0.0f;
    g_status.integral_yaw = 0.0f;
    g_status.integral_rate = 0.0f;

    g_integral_yaw = 0.0f;
    g_integral_rate = 0.0f;
    g_rate_target = 0.0f;
    g_last_rate_error = 0.0f;
    g_div = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     转向环 5ms 调度
// 参数说明     void
// 返回参数     void
// 使用示例     主循环在 balance_poll() 之后调用 turn_control_poll();
// 备注信息     外环 20ms：
//              error = wrap(target_yaw - yaw)；
//              rate_target = Kp_yaw×error + Ki_yaw×∫error - Kd_yaw×yaw_rate，限幅 ±YawRateMax；
//              内环 5ms：
//              rate_error = rate_target - yaw_rate；
//              turn = Dir×(Kp_rate×rate_error + Ki_rate×∫rate_error + Kd_rate×Δrate_error)，限幅 ±TurnMax；
//              turn > 0 左转：左轮 duty - turn，右轮 duty + turn。
//              平衡停止或 IMU 未就绪时自动停止转向，不覆盖平衡停止时的零输出。
// 实现来源     混合：balance_get_status / imu_get_data / motor_set_duty（自写）
//              + 双环 PID 与限幅（自写，结构参考学长 yaw_loop / turn_loop2）
//-------------------------------------------------------------------------------------------------------------------
void turn_control_poll(void)
{
    balance_status_t bst;
    imu_data_t imu;
    float error;
    float i_limit;
    float rate_target;
    float rate_error;
    float turn_raw;
    float out;
    int16_t turn_i;
    int16_t duty_left;
    int16_t duty_right;

    if (!g_status.enabled)
    {
        return;
    }

    balance_get_status(&bst);
    if (!bst.enabled)
    {
        turn_control_stop();
        return;
    }

    imu_get_data(&imu);
    if (!imu.ready)
    {
        turn_control_stop();
        return;
    }

    error = g_param.target_yaw - imu.yaw;
    while (error > 180.0f)
    {
        error -= 360.0f;
    }
    while (error < -180.0f)
    {
        error += 360.0f;
    }

    g_div++;
    if (g_div >= TURN_OUTER_DIV)
    {
        g_div = 0;

        if (g_param.ki_yaw > 0.001f)
        {
            g_integral_yaw += error * TURN_OUTER_DT;
            i_limit = g_param.yaw_rate_max / g_param.ki_yaw;

            if (g_integral_yaw > i_limit)
            {
                g_integral_yaw = i_limit;
            }
            else if (g_integral_yaw < -i_limit)
            {
                g_integral_yaw = -i_limit;
            }
        }
        else
        {
            g_integral_yaw = 0.0f;
        }

        rate_target = g_param.kp_yaw * error
                      + g_param.ki_yaw * g_integral_yaw
                      - g_param.kd_yaw * imu.yaw_rate;

        if ((rate_target > g_param.yaw_rate_max) || (rate_target < -g_param.yaw_rate_max))
        {
            g_integral_yaw = 0.0f;
        }

        if (rate_target > g_param.yaw_rate_max)
        {
            rate_target = g_param.yaw_rate_max;
        }
        else if (rate_target < -g_param.yaw_rate_max)
        {
            rate_target = -g_param.yaw_rate_max;
        }

        g_rate_target = rate_target;
    }

    rate_error = g_rate_target - imu.yaw_rate;

    if (g_param.ki_rate > 0.001f)
    {
        g_integral_rate += rate_error * TURN_DT;
        i_limit = g_param.turn_max / g_param.ki_rate;

        if (g_integral_rate > i_limit)
        {
            g_integral_rate = i_limit;
        }
        else if (g_integral_rate < -i_limit)
        {
            g_integral_rate = -i_limit;
        }
    }
    else
    {
        g_integral_rate = 0.0f;
    }

    turn_raw = g_param.kp_rate * rate_error
               + g_param.ki_rate * g_integral_rate
               + g_param.kd_rate * (rate_error - g_last_rate_error);
    g_last_rate_error = rate_error;

    out = (float)g_param.dir * turn_raw;

    if ((out > g_param.turn_max) || (out < -g_param.turn_max))
    {
        g_integral_rate = 0.0f;
    }

    if (out > g_param.turn_max)
    {
        out = g_param.turn_max;
    }
    else if (out < -g_param.turn_max)
    {
        out = -g_param.turn_max;
    }

    g_status.running = 1;
    g_status.target_yaw = g_param.target_yaw;
    g_status.yaw = imu.yaw;
    g_status.yaw_rate = imu.yaw_rate;
    g_status.error = error;
    g_status.rate_target = g_rate_target;
    g_status.rate_error = rate_error;
    g_status.turn = out;
    g_status.integral_yaw = g_integral_yaw;
    g_status.integral_rate = g_integral_rate;

    turn_i = (int16_t)((out >= 0.0f) ? (out + 0.5f) : (out - 0.5f));
    duty_left = (int16_t)(bst.duty - turn_i);
    duty_right = (int16_t)(bst.duty + turn_i);
    motor_set_duty(duty_left, duty_right);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取转向环参数
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     turn_control_param_t p; turn_control_get_param(&p);
// 备注信息     返回 RAM 中的当前参数。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void turn_control_set_target_yaw(float target_yaw)
{
    if (target_yaw < -360.0f)
    {
        target_yaw = -360.0f;
    }
    else if (target_yaw > 360.0f)
    {
        target_yaw = 360.0f;
    }

    g_param.target_yaw = target_yaw;
    g_status.target_yaw = target_yaw;
}

void turn_control_get_param(turn_control_param_t *out)
{
    if (out == NULL)
    {
        return;
    }

    *out = g_param;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置转向环参数（只改 RAM）
// 参数说明     param       参数结构体指针
// 返回参数     void
// 使用示例     turn_control_set_param(&p);
// 备注信息     自动限幅；目标 yaw 或积分增益变化时清双环积分。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void turn_control_set_param(const turn_control_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    if ((param->target_yaw != g_param.target_yaw)
        || (param->ki_yaw != g_param.ki_yaw)
        || (param->ki_rate != g_param.ki_rate))
    {
        g_integral_yaw = 0.0f;
        g_integral_rate = 0.0f;
        g_last_rate_error = 0.0f;
        g_status.integral_yaw = 0.0f;
        g_status.integral_rate = 0.0f;
    }

    g_param = *param;
    turn_control_clamp_param(&g_param);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取转向环状态
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     turn_control_status_t s; turn_control_get_status(&s);
// 备注信息     供 Turn Status / TurnLoop 列表显示。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void turn_control_get_status(turn_control_status_t *out)
{
    if (out == NULL)
    {
        return;
    }

    *out = g_status;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     保存转向环参数到 DFlash
// 参数说明     void
// 返回参数     uint8_t     0=完成，1=回读校验失败
// 使用示例     Turn Param 页 KEY4 调用
// 备注信息     擦除 page 5 并写 12 个 uint32；写后回读校验。
// 实现来源     混合：flash_erase_page / flash_write_page / flash_read_page（逐飞库）
//              + 打包与校验（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t turn_control_save(void)
{
    memset(&g_settings, 0, sizeof(g_settings));

    g_settings.magic = TURN_MAGIC;
    g_settings.target_x10 = (int32_t)(g_param.target_yaw * 10.0f
                                      + ((g_param.target_yaw >= 0.0f) ? 0.5f : -0.5f));
    g_settings.kp_yaw_x1000 = (int32_t)(g_param.kp_yaw * 1000.0f + 0.5f);
    g_settings.ki_yaw_x1000 = (int32_t)(g_param.ki_yaw * 1000.0f + 0.5f);
    g_settings.kd_yaw_x1000 = (int32_t)(g_param.kd_yaw * 1000.0f + 0.5f);
    g_settings.kp_rate_x1000 = (int32_t)(g_param.kp_rate * 1000.0f + 0.5f);
    g_settings.ki_rate_x1000 = (int32_t)(g_param.ki_rate * 1000.0f + 0.5f);
    g_settings.kd_rate_x1000 = (int32_t)(g_param.kd_rate * 1000.0f + 0.5f);
    g_settings.yaw_rate_max_x10 = (int32_t)(g_param.yaw_rate_max * 10.0f + 0.5f);
    g_settings.turn_max_x10 = (int32_t)(g_param.turn_max * 10.0f + 0.5f);
    g_settings.dir = (int32_t)g_param.dir;
    g_settings.check = turn_control_checksum((const uint32_t *)&g_settings, TURN_SETTINGS_WORDS);

    flash_erase_page(0, TURN_PAGE);
    flash_write_page(0, TURN_PAGE, (const uint32 *)&g_settings, TURN_SETTINGS_WORDS);

    {
        turn_settings_t verify;
        flash_read_page(0, TURN_PAGE, (uint32 *)&verify, TURN_SETTINGS_WORDS);
        if ((verify.magic != TURN_MAGIC)
            || (verify.check != turn_control_checksum((const uint32_t *)&verify,
                                                       TURN_SETTINGS_WORDS)))
        {
            return 1;
        }
    }

    return 0;
}