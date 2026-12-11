/*
 * wifi_scope.c
 *
 * WiFi 示波器：CPU0 采集参数，CPU1 通过逐飞助手示波器帧发送。
 * 参数映射集中在 wifi_scope_poll()，改传递内容只改这里。
 */

#include "wifi_scope.h"
#include "imu.h"

// CPU0 写、CPU1 读，放默认 .bss（CPU0 DSPR，非缓存，两核看到同一份数据）。
static volatile float g_scope_data[WIFI_SCOPE_CHANNEL_NUM];

#pragma section all "cpu1_dsram"
static float g_scope_send_buffer[WIFI_SCOPE_CHANNEL_NUM];   // CPU1 发送缓冲
static seekfree_assistant_oscilloscope_struct g_scope_config;
static uint32_t g_scope_last_send_ms;                        // 上次发送时刻，单位 ms
#pragma section all restore

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     采集参数到共享数组
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU0 主循环中调用 wifi_scope_poll();
// 备注信息     只在 CPU0 调用。读取 IMU 快照并写入 0~5 通道；6~7 通道留给 wifi_scope_set()。
//              参数映射集中在下方几行，要换传递内容只改这里。
// 实现来源     混合：imu_get_data（自写模块）+ 参数映射（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_poll(void)
{
    imu_data_t imu;

    imu_get_data(&imu);

    g_scope_data[0] = imu.acc[0];   // AX，单位 m/s2
    g_scope_data[1] = imu.acc[1];   // AY，单位 m/s2
    g_scope_data[2] = imu.acc[2];   // AZ，单位 m/s2
    g_scope_data[3] = imu.gyro[0];  // GX，单位 deg/s
    g_scope_data[4] = imu.gyro[1];  // GY，单位 deg/s
    g_scope_data[5] = imu.gyro[2];  // GZ，单位 deg/s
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

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置指定通道的参数值
// 参数说明     channel     通道号，0~WIFI_SCOPE_CHANNEL_NUM-1，超出范围忽略
// 参数说明     value       要显示的值
// 返回参数     void
// 使用示例     wifi_scope_set(6, pid_output);
// 备注信息     只在 CPU0 调用。用于以后接入电机速度、角度、PID 输出等控制量；
//              wifi_scope_poll() 会覆盖 0~5 通道，扩展量建议用 6~7。
// 实现来源     自写：共享数组写入
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_set(uint8_t channel, float value)
{
    if (channel < WIFI_SCOPE_CHANNEL_NUM)
    {
        g_scope_data[channel] = value;
    }
}