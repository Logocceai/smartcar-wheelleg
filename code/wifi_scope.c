/*
 * wifi_scope.c
 *
 * WiFi 示波器：CPU0 采集参数，CPU1 通过逐飞助手示波器帧发送。
 * 参数映射集中在 wifi_scope_poll()，改传递内容只改这里。
 */

#include "wifi_scope.h"
#include "imu.h"
#include "balance.h"

// CPU0 写、CPU1 读，放默认 .bss（CPU0 DSPR，非缓存，两核看到同一份数据）。
static volatile float g_scope_data[WIFI_SCOPE_CHANNEL_NUM];

#pragma section all "cpu1_dsram"
static float g_scope_send_buffer[WIFI_SCOPE_CHANNEL_NUM];   // CPU1 发送缓冲
static seekfree_assistant_oscilloscope_struct g_scope_config;
static uint32_t g_scope_last_send_ms;                        // 上次发送时刻，单位 ms
#pragma section all restore

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     采集 PID 调参参数到共享数组
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU0 主循环中调用 wifi_scope_poll();
// 备注信息     只在 CPU0 调用。通道映射：
//              0=Run(0/1), 1=Pitch(deg), 2=Target(deg), 3=Rate(deg/s),
//              4=Duty(%), 5=P(%), 6=D(%), 7=I(%)。
//              P/D/I 已乘 Dir、未限幅；Duty 已乘 Dir、已限幅；未使能时 4~7 为 0。
// 实现来源     混合：imu_get_data / balance_get_status / balance_get_param（自写）
//              + 参数映射（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_poll(void)
{
    imu_data_t imu;
    balance_status_t st;
    balance_param_t param;
    float error;
    float p_term;
    float d_term;
    float i_term;

    imu_get_data(&imu);
    balance_get_status(&st);
    balance_get_param(&param);

    g_scope_data[0] = st.enabled ? 1.0f : 0.0f;
    g_scope_data[1] = imu.pitch;
    g_scope_data[2] = param.target;
    g_scope_data[3] = imu.pitch_rate;

    if (st.enabled)
    {
        error = imu.pitch - param.target;
        p_term = (float)param.dir * param.kp * error / 100.0f;
        d_term = (float)param.dir * param.kd * imu.pitch_rate / 100.0f;
        i_term = (float)param.dir * param.ki * st.integral / 100.0f;

        g_scope_data[4] = (float)st.duty / 100.0f;
        g_scope_data[5] = p_term;
        g_scope_data[6] = d_term;
        g_scope_data[7] = i_term;
    }
    else
    {
        g_scope_data[4] = 0.0f;
        g_scope_data[5] = 0.0f;
        g_scope_data[6] = 0.0f;
        g_scope_data[7] = 0.0f;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     初始化逐飞助手示波器
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU1 的 TCP 连接成功后调用 wifi_scope_init();
// 备注信息     只在 CPU1 调用。绑定逐飞助手 WiFi SPI 接口并配置 8 通道示波器，
//              必须在 wifi_spi_init 和 wifi_spi_socket_connect 成功之后调用。
// 实现来源     混合：seekfree_assistant_interface_init / oscilloscope_config（逐飞库）+ 配置（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_init(void)
{
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
    seekfree_assistant_oscilloscope_config(&g_scope_config, WIFI_SCOPE_CHANNEL_NUM, g_scope_send_buffer);
    g_scope_last_send_ms = system_getval_ms();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     周期发送示波器数据
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU1 的 wifi_task() 中、TCP_OK 时调用 wifi_scope_task();
// 备注信息     只在 CPU1 调用。内部按 WIFI_SCOPE_PERIOD_MS 分频，约 50Hz 发送一帧；
//              调用前必须已执行 wifi_scope_init()。发送阻塞只影响 CPU1。
// 实现来源     混合：seekfree_assistant_oscilloscope_send（逐飞库）+ 分频与缓冲拷贝（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_task(void)
{
    uint32_t now;
    uint8_t i;

    now = system_getval_ms();
    if ((uint32_t)(now - g_scope_last_send_ms) < WIFI_SCOPE_PERIOD_MS)
    {
        return;
    }

    g_scope_last_send_ms = now;

    for (i = 0; i < WIFI_SCOPE_CHANNEL_NUM; i++)
    {
        g_scope_send_buffer[i] = g_scope_data[i];
    }

    seekfree_assistant_oscilloscope_send(&g_scope_config);
}
