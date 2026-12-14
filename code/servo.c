/*
 * servo.c
 *
 * BDS300 舵机驱动：四路 50 Hz PWM，角度 0~180 对应脉宽 0.5~2.5 ms。
 * 角度换算和软件限幅在本模块完成；PWM 输出调用逐飞库。
 */

#include "servo.h"

static const pwm_channel_enum servo_pwm_channel[SERVO_COUNT] =
{
    SERVO_PWM_LF,
    SERVO_PWM_RF,
    SERVO_PWM_LB,
    SERVO_PWM_RB,
};

static float servo_angle[SERVO_COUNT] =
{
    SERVO_ANGLE_CENTER,
    SERVO_ANGLE_CENTER,
    SERVO_ANGLE_CENTER,
    SERVO_ANGLE_CENTER,
};

// 每路机械零点补偿：实际输出角 = 90 + dir*(逻辑角-90) + servo_trim[id]
// 上电时从 DFlash 第 1 页加载；无效则用默认值
static float servo_trim[SERVO_COUNT] =
{
    SERVO_TRIM_DEFAULT_LF,
    SERVO_TRIM_DEFAULT_RF,
    SERVO_TRIM_DEFAULT_LB,
    SERVO_TRIM_DEFAULT_RB,
};

// 每路方向：+1=逻辑角增大时输出角增大，-1=反向
static const int8_t servo_dir[SERVO_COUNT] =
{
    SERVO_DIR_LF,
    SERVO_DIR_RF,
    SERVO_DIR_LB,
    SERVO_DIR_RB,
};

// DFlash 第 1 页的零偏存储结构：magic + 4 个 0.1 度单位的 int16 + check
typedef struct
{
    uint32_t magic;
    int16_t trim[SERVO_COUNT];
    uint32_t check;
} servo_trim_settings_t;

static servo_trim_settings_t g_servo_trim_settings;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算零偏参数校验值
// 参数说明     settings    零偏结构体指针
// 返回参数     uint32_t    校验值
// 使用示例     内部使用
// 备注信息     按字节累加 magic 和 4 个 trim，不包含最后的 check。
// 实现来源     自写：与 settings_checksum 同思路
//-------------------------------------------------------------------------------------------------------------------
static uint32_t servo_trim_checksum(const servo_trim_settings_t *settings)
{
    const uint8_t *p = (const uint8_t *)settings;
    uint32_t sum = 0;
    uint16_t i;

    for (i = 0; i < (uint16_t)(sizeof(servo_trim_settings_t) - sizeof(uint32_t)); i++)
    {
        sum = (sum << 1) + p[i];
    }

    return sum;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     角度换算为 PWM 占空比
// 参数说明     angle       舵机角度，0~180 度
// 返回参数     uint32      逐飞库占空比，0~PWM_DUTY_MAX
// 使用示例     内部使用
// 备注信息     50 Hz 周期 20 ms，0.5~2.5 ms 对应 250~1250；
//              90 度算出 750，即 1.5 ms 中位。
// 实现来源     自写：线性换算（逐飞 pwm_set_duty 的占空比语义）
//-------------------------------------------------------------------------------------------------------------------
static uint32 servo_angle_to_duty(float angle)
{
    return (uint32)(SERVO_DUTY_MIN
                    + angle * (float)(SERVO_DUTY_MAX - SERVO_DUTY_MIN) / 180.0f
                    + 0.5f);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从 DFlash 加载四路零偏
// 参数说明     void
// 返回参数     void
// 使用示例     servo_init() 内部调用
// 备注信息     读取 DFlash 第 1 页并校验；无效时使用 SERVO_TRIM_DEFAULT_*。
//              加载后把 trim 限在 SERVO_TRIM_MIN~MAX。
// 实现来源     混合：flash_read_page（逐飞库）+ 校验与默认值（自写）
//-------------------------------------------------------------------------------------------------------------------
void servo_trim_load(void)
{
    uint8 i;

    flash_read_page(0, SERVO_TRIM_PAGE, (uint32 *)&g_servo_trim_settings,
                    (uint16)(sizeof(servo_trim_settings_t) / sizeof(uint32_t)));

    if ((g_servo_trim_settings.magic != SERVO_TRIM_MAGIC)
        || (g_servo_trim_settings.check != servo_trim_checksum(&g_servo_trim_settings)))
    {
        servo_trim[SERVO_LF] = SERVO_TRIM_DEFAULT_LF;
        servo_trim[SERVO_RF] = SERVO_TRIM_DEFAULT_RF;
        servo_trim[SERVO_LB] = SERVO_TRIM_DEFAULT_LB;
        servo_trim[SERVO_RB] = SERVO_TRIM_DEFAULT_RB;
        return;
    }

    for (i = 0; i < SERVO_COUNT; i++)
    {
        servo_trim[i] = (float)g_servo_trim_settings.trim[i] / 10.0f;

        if (servo_trim[i] < SERVO_TRIM_MIN)
        {
            servo_trim[i] = SERVO_TRIM_MIN;
        }
        else if (servo_trim[i] > SERVO_TRIM_MAX)
        {
            servo_trim[i] = SERVO_TRIM_MAX;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     保存四路零偏到 DFlash
// 参数说明     void
// 返回参数     uint8_t     0=完成
// 使用示例     Servo Trim 页 KEY4 调用
// 备注信息     擦除第 1 页并写入 4 个 uint32；耗时几十毫秒，只在主循环调用。
// 实现来源     混合：flash_erase_page / flash_write_page（逐飞库）+ 打包与校验（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t servo_trim_save(void)
{
    uint8 i;

    for (i = 0; i < SERVO_COUNT; i++)
    {
        if (servo_trim[i] >= 0.0f)
        {
            g_servo_trim_settings.trim[i] = (int16_t)(servo_trim[i] * 10.0f + 0.5f);
        }
        else
        {
            g_servo_trim_settings.trim[i] = (int16_t)(servo_trim[i] * 10.0f - 0.5f);
        }
    }

    g_servo_trim_settings.magic = SERVO_TRIM_MAGIC;
    g_servo_trim_settings.check = servo_trim_checksum(&g_servo_trim_settings);

    flash_erase_page(0, SERVO_TRIM_PAGE);
    flash_write_page(0, SERVO_TRIM_PAGE, (const uint32 *)&g_servo_trim_settings,
                     (uint16)(sizeof(servo_trim_settings_t) / sizeof(uint32_t)));

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     四路舵机初始化
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 中 motor_init() 之后调用
// 备注信息     先从 DFlash 第 1 页加载四路零偏；四路初始化为 50 Hz、
//              逻辑 90 度中位，实际脉宽角 = 90 + 每路 trim。
//              上电调用一次，之后由 servo_set_angle 改变角度。
// 实现来源     混合：pwm_init（逐飞库）+ 通道表、零偏加载与中位（自写）
//-------------------------------------------------------------------------------------------------------------------
void servo_init(void)
{
    uint8 i;
    float output;

#if (SERVO_TRIM_LOAD_ENABLE != 0)
    servo_trim_load();
#else
    for (i = 0; i < SERVO_COUNT; i++)
    {
        servo_trim[i] = 0.0f;
    }
#endif

    for (i = 0; i < SERVO_COUNT; i++)
    {
        output = SERVO_ANGLE_CENTER + servo_trim[i];
        servo_angle[i] = SERVO_ANGLE_CENTER;
        pwm_init(servo_pwm_channel[i], SERVO_FREQ, servo_angle_to_duty(output));
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置单路舵机角度
// 参数说明     id          舵机通道，SERVO_LF/RF/LB/RB
// 参数说明     angle       目标角度，单位度
// 返回参数     void
// 使用示例     servo_set_angle(SERVO_LF, 95.0f);
// 备注信息     输入是逻辑角（菜单显示角）；先按 20~110 度逻辑限幅，
//              再按每路方向 sign 和 trim 得到实际输出角，再按 0~180 度输出限幅。
//              输出被限幅时回算逻辑角，保证菜单显示与实际输出一致。
//              非法通道直接返回。只允许主循环或控制中断调用。
// 实现来源     混合：pwm_set_duty（逐飞库）+ 限幅与换算（自写）
//-------------------------------------------------------------------------------------------------------------------
void servo_set_angle(servo_id_enum id, float angle)
{
    float output;

    if ((uint8)id >= (uint8)SERVO_COUNT)
    {
        return;
    }

    if (angle < SERVO_LOGICAL_MIN)
    {
        angle = SERVO_LOGICAL_MIN;
    }
    else if (angle > SERVO_LOGICAL_MAX)
    {
        angle = SERVO_LOGICAL_MAX;
    }

    output = SERVO_ANGLE_CENTER
             + (float)servo_dir[id] * (angle - SERVO_ANGLE_CENTER)
             + servo_trim[id];

    if (output < SERVO_OUTPUT_MIN)
    {
        output = SERVO_OUTPUT_MIN;
        angle = SERVO_ANGLE_CENTER
                + (output - SERVO_ANGLE_CENTER - servo_trim[id]) / (float)servo_dir[id];
    }
    else if (output > SERVO_OUTPUT_MAX)
    {
        output = SERVO_OUTPUT_MAX;
        angle = SERVO_ANGLE_CENTER
                + (output - SERVO_ANGLE_CENTER - servo_trim[id]) / (float)servo_dir[id];
    }

    servo_angle[id] = angle;
    pwm_set_duty(servo_pwm_channel[id], servo_angle_to_duty(output));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     同时设置四路舵机角度
// 参数说明     lf          左前角度
// 参数说明     rf          右前角度
// 参数说明     lb          左后角度
// 参数说明     rb          右后角度
// 返回参数     void
// 使用示例     servo_set_all(90.0f, 90.0f, 90.0f, 90.0f);
// 备注信息     形参顺序固定为 LF/RF/LB/RB，避免学长代码里
//              声明顺序与实现顺序不一致的问题。
// 实现来源     自写：逐路调用 servo_set_angle
//-------------------------------------------------------------------------------------------------------------------
void servo_set_all(float lf, float rf, float lb, float rb)
{
    servo_set_angle(SERVO_LF, lf);
    servo_set_angle(SERVO_RF, rf);
    servo_set_angle(SERVO_LB, lb);
    servo_set_angle(SERVO_RB, rb);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     四路回中
// 参数说明     void
// 返回参数     void
// 使用示例     servo_center_all();
// 备注信息     四路都设为 90 度中位，用于测试页退出和上电基准姿态。
// 实现来源     自写：调用 servo_set_all
//-------------------------------------------------------------------------------------------------------------------
void servo_center_all(void)
{
    servo_set_all(SERVO_ANGLE_CENTER, SERVO_ANGLE_CENTER,
                  SERVO_ANGLE_CENTER, SERVO_ANGLE_CENTER);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取单路舵机当前命令角度
// 参数说明     id          舵机通道，SERVO_LF/RF/LB/RB
// 返回参数     float       当前命令角度，单位度；非法通道返回 0
// 使用示例     float angle = servo_get_angle(SERVO_LF);
// 备注信息     返回逻辑角度（菜单显示角），不是实际脉宽角；
//              实际脉宽角 = 逻辑角 + servo_trim[id]。
//              BDS300 没有角度反馈线。
// 实现来源     自写：读取模块内角度缓存
//-------------------------------------------------------------------------------------------------------------------
float servo_get_angle(servo_id_enum id)
{
    if ((uint8)id >= (uint8)SERVO_COUNT)
    {
        return 0.0f;
    }

    return servo_angle[id];
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取单路零偏
// 参数说明     id          舵机通道，SERVO_LF/RF/LB/RB
// 返回参数     float       当前 trim，单位度；非法通道返回 0
// 使用示例     float t = servo_get_trim(SERVO_LF);
// 备注信息     返回 RAM 中的当前值；保存前可能未写入 Flash。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
float servo_get_trim(servo_id_enum id)
{
    if ((uint8)id >= (uint8)SERVO_COUNT)
    {
        return 0.0f;
    }

    return servo_trim[id];
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置单路零偏
// 参数说明     id          舵机通道，SERVO_LF/RF/LB/RB
// 参数说明     trim        目标零偏，单位度
// 返回参数     void
// 使用示例     servo_set_trim(SERVO_LF, -2.0f);
// 备注信息     只改 RAM，按 SERVO_TRIM_MIN~MAX 限幅；持久化调用 servo_trim_save()。
//              改完后需要调用 servo_set_angle() 才会刷新 PWM。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void servo_set_trim(servo_id_enum id, float trim)
{
    if ((uint8)id >= (uint8)SERVO_COUNT)
    {
        return;
    }

    if (trim < SERVO_TRIM_MIN)
    {
        trim = SERVO_TRIM_MIN;
    }
    else if (trim > SERVO_TRIM_MAX)
    {
        trim = SERVO_TRIM_MAX;
    }

    servo_trim[id] = trim;
}
