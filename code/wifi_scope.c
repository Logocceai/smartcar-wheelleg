/*
 * wifi_scope.c
 *
 * WiFi 示波器：CPU0 采集 12 通道，CPU1 按 JustFloat 协议发送给 VOFA+。
 * JustFloat 帧：12 个 little-endian float + 00 00 80 7F。
 */

#include "wifi_scope.h"
#include "imu.h"
#include "balance.h"
#include "speed_control.h"
#include "zf_device_wifi_spi.h"
#include <string.h>

// CPU0 写、CPU1 读，放默认 .bss（CPU0 DSPR，非缓存，两核看到同一份数据）。
static volatile float g_scope_data[WIFI_SCOPE_CHANNEL_NUM];

#pragma section all "cpu1_dsram"
static uint8_t g_scope_send_buffer[WIFI_SCOPE_CHANNEL_NUM * 4 + 4]; // 12 float + 4 字节帧尾
static uint32_t g_scope_last_send_ms;                               // 上次发送时刻，单位 ms
#pragma section all restore

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     采集 12 通道调试量到共享数组
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU0 主循环中调用 wifi_scope_poll();
// 备注信息     只在 CPU0 调用。通道：
//              0=Run，1=SpdT(mm/s)，2=SpdA(mm/s)，3=SpdErr(mm/s)，
//              4=Out(mm)，5=LegX(mm)，6=Duty(%)，7=Pitch(deg)，
//              8=Kp(mm/RPM)，9=Ki，10=Kd，11=OutRate(mm/s)。
// 实现来源     混合：imu_get_data / balance_get_status / speed_control_get_status（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_poll(void)
{
    imu_data_t imu;
    balance_status_t bst;
    speed_control_status_t sst;
    speed_control_param_t param;

    imu_get_data(&imu);
    balance_get_status(&bst);
    speed_control_get_status(&sst);
    speed_control_get_param(&param);

    g_scope_data[0] = sst.enabled ? 1.0f : 0.0f;
    g_scope_data[1] = sst.target * SPEED_RPM_TO_MMS;
    g_scope_data[2] = sst.actual * SPEED_RPM_TO_MMS;
    g_scope_data[3] = (sst.target - sst.actual) * SPEED_RPM_TO_MMS;
    g_scope_data[4] = sst.out;
    g_scope_data[5] = sst.x;
    g_scope_data[6] = (float)bst.duty / 100.0f;
    g_scope_data[7] = imu.pitch;
    g_scope_data[8] = param.kp;
    g_scope_data[9] = param.ki;
    g_scope_data[10] = param.kd;
    g_scope_data[11] = param.out_rate;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     初始化 WiFi 发送
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU1 的 TCP 连接成功后调用 wifi_scope_init();
// 备注信息     只在 CPU1 调用。保留 seekfree_assistant_interface_init 以支持命令接收；
//              JustFloat 发送不需要示波器配置。
// 实现来源     混合：seekfree_assistant_interface_init（逐飞库）+ 时间初始化（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_init(void)
{
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
    g_scope_last_send_ms = system_getval_ms();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     周期发送 JustFloat 帧
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU1 的 wifi_task() 中、TCP_OK 时调用 wifi_scope_task();
// 备注信息     只在 CPU1 调用。每 20ms 把 12 个 float 拷到 CPU1 缓冲，
//              追加 00 00 80 7F 后发送；发送阻塞只影响 CPU1。
// 实现来源     混合：wifi_spi_send_buffer（逐飞库）+ 帧打包（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_task(void)
{
    uint32_t now;
    uint8_t i;
    float value;

    now = system_getval_ms();
    if ((uint32_t)(now - g_scope_last_send_ms) < WIFI_SCOPE_PERIOD_MS)
    {
        return;
    }

    g_scope_last_send_ms = now;

    for (i = 0; i < WIFI_SCOPE_CHANNEL_NUM; i++)
    {
        value = g_scope_data[i];
        memcpy(&g_scope_send_buffer[i * 4], &value, 4);
    }

    g_scope_send_buffer[WIFI_SCOPE_CHANNEL_NUM * 4 + 0] = 0x00;
    g_scope_send_buffer[WIFI_SCOPE_CHANNEL_NUM * 4 + 1] = 0x00;
    g_scope_send_buffer[WIFI_SCOPE_CHANNEL_NUM * 4 + 2] = 0x80;
    g_scope_send_buffer[WIFI_SCOPE_CHANNEL_NUM * 4 + 3] = 0x7F;

    wifi_spi_send_buffer(g_scope_send_buffer, WIFI_SCOPE_CHANNEL_NUM * 4 + 4);
}
