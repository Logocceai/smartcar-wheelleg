#ifndef CODE_WIFI_SCOPE_H_
#define CODE_WIFI_SCOPE_H_

#include "zf_common_headfile.h"

#define WIFI_SCOPE_CHANNEL_NUM      (12)    // VOFA+ JustFloat 通道数
#define WIFI_SCOPE_PERIOD_MS        (20)    // 发送周期，20ms = 50Hz

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     采集调试量到共享数组
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU0 主循环中调用 wifi_scope_poll();
// 备注信息     只在 CPU0 调用。通道映射：
//              0=Run，1=SpdT(mm/s)，2=SpdA(mm/s)，3=SpdErr(mm/s)，
//              4=Out(mm)，5=LegX(mm)，6=Duty(%)，7=Pitch(deg)，
//              8=Kp(mm/RPM)，9=Ki，10=Kd，11=OutRate(mm/s)。
// 实现来源     混合：imu_get_data / balance_get_status / speed_control_get_status（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_poll(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     初始化 WiFi 发送
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU1 的 TCP 连接成功后调用 wifi_scope_init();
// 备注信息     只在 CPU1 调用。绑定逐飞助手接收接口（保留命令通道），
//              JustFloat 发送不需要额外配置。
// 实现来源     混合：seekfree_assistant_interface_init（逐飞库）+ 时间初始化（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_init(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     周期发送 JustFloat 帧
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU1 的 wifi_task() 中、TCP_OK 时调用 wifi_scope_task();
// 备注信息     只在 CPU1 调用。每 20ms 发送 12 个 little-endian float
//              + 帧尾 00 00 80 7F；发送阻塞只影响 CPU1。
// 实现来源     混合：wifi_spi_send_buffer（逐飞库）+ 帧打包（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_task(void);

#endif
