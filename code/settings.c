/*
 * settings.c
 *
 * 参数存储：DFlash 第 0 页保存 WiFi 目标 IP 和预留参数。
 * 后续 PID 等参数可以往 settings_t 里加字段，复用保存接口。
 */

#include "settings.h"

static settings_t g_settings;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算参数校验值
// 参数说明     settings    参数结构体指针
// 返回参数     uint32_t    校验值
// 使用示例     g_settings.check = settings_checksum(&g_settings);
// 备注信息     按字节累加 magic、IP 和预留字段，不包含最后的 check 字段。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static uint32_t settings_checksum(const settings_t *settings)
{
    const uint8_t *p = (const uint8_t *)settings;
    uint32_t sum = 0;
    uint16_t i;

    for (i = 0; i < (uint16_t)(sizeof(settings_t) - sizeof(uint32_t)); i++)
    {
        sum = (sum << 1) + p[i];
    }

    return sum;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     参数存储初始化
// 参数说明     default_ip  首次上电或数据无效时使用的默认 IP，可为 NULL
// 返回参数     void
// 使用示例     settings_init(WIFI_TARGET_IP);
// 备注信息     从 DFlash 第 0 页读取参数并校验；无效时写入默认值。
//              只在 CPU0 启动阶段调用一次，内部可能执行一次 Flash 擦写。
// 实现来源     混合：flash_read_page / flash_write_page / flash_erase_page（逐飞库）+ 校验与默认值（自写）
//-------------------------------------------------------------------------------------------------------------------
void settings_init(const char *default_ip)
{
    flash_read_page(0, SETTINGS_PAGE, (uint32 *)&g_settings, (uint16)(sizeof(settings_t) / sizeof(uint32_t)));

    if ((g_settings.magic != SETTINGS_MAGIC)
        || (g_settings.check != settings_checksum(&g_settings))
        || (g_settings.wifi_target_ip[0] == '\0'))
    {
        memset(&g_settings, 0, sizeof(g_settings));
        g_settings.magic = SETTINGS_MAGIC;
        g_settings.reserved[0] = SETTINGS_MOTOR_DUTY_DEFAULT;
        g_settings.reserved[1] = SETTINGS_MOTOR_DUTY_MAGIC;

        if (default_ip != NULL)
        {
            strncpy(g_settings.wifi_target_ip, default_ip, sizeof(g_settings.wifi_target_ip) - 1);
            g_settings.wifi_target_ip[sizeof(g_settings.wifi_target_ip) - 1] = '\0';
        }

        g_settings.check = settings_checksum(&g_settings);
        settings_save();
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取参数结构体
// 参数说明     void
// 返回参数     settings_t * 参数结构体指针，不要释放
// 使用示例     settings_t *s = settings_get();
// 备注信息     返回的是 RAM 中的副本，修改后调用 settings_save() 才会写入 Flash。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
settings_t *settings_get(void)
{
    return &g_settings;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置 WiFi 目标 IP（只改 RAM）
// 参数说明     ip          以 '\0' 结尾的 IP 字符串
// 返回参数     void
// 使用示例     settings_set_wifi_ip("192.168.1.100");
// 备注信息     只更新 RAM，不写 Flash；需要持久化时再调用 settings_save()。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void settings_set_wifi_ip(const char *ip)
{
    if (ip == NULL)
    {
        return;
    }

    strncpy(g_settings.wifi_target_ip, ip, sizeof(g_settings.wifi_target_ip) - 1);
    g_settings.wifi_target_ip[sizeof(g_settings.wifi_target_ip) - 1] = '\0';
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     保存参数到 Flash
// 参数说明     void
// 返回参数     uint8_t     0=完成
// 使用示例     settings_save();
// 备注信息     会擦除 DFlash 第 0 页再写入，耗时约几十毫秒，只在主循环调用。
//              不要在高频任务或中断中调用。
// 实现来源     混合：flash_erase_page / flash_write_page（逐飞库）+ 校验计算（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t settings_save(void)
{
    g_settings.check = settings_checksum(&g_settings);

    flash_erase_page(0, SETTINGS_PAGE);
    flash_write_page(0, SETTINGS_PAGE, (const uint32 *)&g_settings,
                     (uint16)(sizeof(settings_t) / sizeof(uint32_t)));

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取电机速度参数
// 参数说明     void
// 返回参数     uint16_t    占空比 0~5000
// 使用示例     uint16_t duty = settings_get_motor_duty();
// 备注信息     从未保存过或数据越界时返回默认 1500（15%）。
// 实现来源     自写：读取 reserved[0]，用 reserved[1] 判断有效
//-------------------------------------------------------------------------------------------------------------------
uint16_t settings_get_motor_duty(void)
{
    if (g_settings.reserved[1] != SETTINGS_MOTOR_DUTY_MAGIC)
    {
        return SETTINGS_MOTOR_DUTY_DEFAULT;
    }

    if (g_settings.reserved[0] > SETTINGS_MOTOR_DUTY_MAX)
    {
        return SETTINGS_MOTOR_DUTY_DEFAULT;
    }

    return (uint16_t)g_settings.reserved[0];
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置电机速度参数（只改 RAM）
// 参数说明     duty        占空比 0~5000
// 返回参数     void
// 使用示例     settings_set_motor_duty(1500);
// 备注信息     只更新 RAM，需要持久化时调用 settings_save()。超范围自动限到 5000。
// 实现来源     自写：写入 reserved[0] 并标记 reserved[1]
//-------------------------------------------------------------------------------------------------------------------
void settings_set_motor_duty(uint16_t duty)
{
    if (duty > SETTINGS_MOTOR_DUTY_MAX)
    {
        duty = SETTINGS_MOTOR_DUTY_MAX;
    }

    g_settings.reserved[0] = duty;
    g_settings.reserved[1] = SETTINGS_MOTOR_DUTY_MAGIC;
}