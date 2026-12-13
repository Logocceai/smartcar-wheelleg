#ifndef CODE_WIFI_SCOPE_H_
#define CODE_WIFI_SCOPE_H_

#include "zf_common_headfile.h"

#define WIFI_SCOPE_CHANNEL_NUM      (8)     // PID 调参专用 8 通道
#define WIFI_SCOPE_PERIOD_MS        (20)    // 发送周期，20ms = 50Hz

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     采集参数到共享数组
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU0 主循环中调用 wifi_scope_poll();
// 备注信息     只在 CPU0 调用。0=Run，1=Pitch，2=Target，3=Rate，
//              4=Duty%，5=P%，6=D%，7=I%；映射集中在 wifi_scope_poll()。
// 实现来源     混合：imu_get_data（自写模块）+ 参数映射（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_poll(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     初始化逐飞助手示波器
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU1 的 TCP 连接成功后调用 wifi_scope_init();
// 备注信息     只在 CPU1 调用。绑定逐飞助手 WiFi SPI 接口并配置示波器通道，
//              必须在 wifi_spi_init 和 wifi_spi_socket_connect 成功之后调用。
// 实现来源     混合：seekfree_assistant_interface_init / oscilloscope_config（逐飞库）+ 配置（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_init(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     周期发送示波器数据
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU1 的 wifi_task() 中、TCP_OK 时调用 wifi_scope_task();
// 备注信息     只在 CPU1 调用。内部按 WIFI_SCOPE_PERIOD_MS 分频，约 50Hz 发送一帧；
//              调用前必须已执行 wifi_scope_init()。发送阻塞只影响 CPU1。
// 实现来源     混合：seekfree_assistant_oscilloscope_send（逐飞库）+ 分频与缓冲拷贝（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_scope_task(void);

#endif /* CODE_WIFI_SCOPE_H_ */
