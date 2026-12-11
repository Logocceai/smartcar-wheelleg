#ifndef CODE_WIFI_H_
#define CODE_WIFI_H_

#include "zf_common_headfile.h"

/* ---------------- 现场配置：换热点或换电脑时必须修改 ---------------- */
#define WIFI_SSID               "YOUR_WIFI_SSID"        // 热点名称，现场修改
#define WIFI_PASSWORD           "YOUR_WIFI_PASSWORD"    // 热点密码，无密码时改成 NULL
#define WIFI_TARGET_IP          "192.168.1.100"         // 电脑无线网卡 IP（逐飞助手 TCP Server），现场修改
#define WIFI_TARGET_PORT        "8080"                  // 逐飞助手 TCP 监听端口
#define WIFI_LOCAL_PORT         "6666"                  // 模块本机端口

#define WIFI_APP_AUTO_CONNECT   (0)                 // 0=上电只自检，按 KEY3 手动连接；1=上电自动连热点+TCP

typedef enum
{
    WIFI_STATE_INIT = 0,    // CPU1 正在初始化或重连
    WIFI_STATE_IDLE,        // 模块正常，未连热点
    WIFI_STATE_TCP_OK,      // 已连热点和 TCP
    WIFI_STATE_FAIL         // 模块初始化失败
} wifi_state_t;

typedef struct
{
    wifi_state_t state;     // 当前状态
    char version[12];       // 模块固件版本，来自 wifi_spi_version
    char mac[20];           // 模块 MAC，来自 wifi_spi_mac_addr
    char ip[25];            // 模块 IP:端口，来自 wifi_spi_ip_addr_port
} wifi_status_t;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CPU1 侧 WiFi 状态初始化
// 参数说明     void
// 返回参数     void
// 使用示例     core1_main 的 cpu_wait_event_ready() 之后调用 wifi_cpu1_boot();
// 备注信息     只在 CPU1 启动阶段调用一次。显式清零 g_started、g_last_command_seq、
//              g_last_retry_ms 和共享状态，避免 CPU1 私有 BSS 上电初值不确定导致
//              wifi_task() 跳过首次初始化。
// 实现来源     自写：CPU1 私有状态 + 跨核共享状态初始化
//-------------------------------------------------------------------------------------------------------------------
void wifi_cpu1_boot(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 任务
// 参数说明     void
// 返回参数     void
// 使用示例     在 core1_main 的 while (TRUE) 中调用 wifi_task();
// 备注信息     只在 CPU1 调用。首次调用会阻塞：模块自检、读版本/MAC，宏开启时再连热点和 TCP。
//              之后每 5 秒检查一次，未连接则重试。阻塞只影响 CPU1，不影响 CPU0。
//              必须在 cpu_wait_event_ready() 之后调用，否则 CPU0 会在同步点等待 WiFi 初始化。
// 实现来源     混合：wifi_spi_init / wifi_spi_socket_connect / wifi_spi_version 等（逐飞库）
//              + 状态机与共享状态写入（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_task(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取 WiFi 状态快照
// 参数说明     out         输出结构体指针，不能为 NULL
// 返回参数     void
// 使用示例     wifi_status_t status; wifi_get_status(&status);
// 备注信息     只在 CPU0 调用。只读跨核共享结构体，不调用 WiFi 库、不阻塞，可在菜单 tick 中调用。
//              写入端先置 INIT、写字符串、最后发布最终状态；本函数只在非 INIT 状态拷贝字符串，
//              并在拷贝后复查状态，避免读到半更新内容。
// 实现来源     自写：跨核共享状态读取
//-------------------------------------------------------------------------------------------------------------------
void wifi_get_status(wifi_status_t *out);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     请求重连 WiFi
// 参数说明     void
// 返回参数     void
// 使用示例     wifi_request_reconnect();
// 备注信息     只在 CPU0 调用。只把共享命令序号加一，不阻塞、不调用 WiFi 库。
//              CPU1 的 wifi_task() 检测到序号变化后执行连热点 + TCP，阻塞只留在 CPU1。
// 实现来源     自写：跨核命令通道
//-------------------------------------------------------------------------------------------------------------------
void wifi_request_reconnect(void);

#endif /* CODE_WIFI_H_ */