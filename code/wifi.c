/*
 * wifi.c
 *
 * WiFi SPI 模块：CPU1 负责初始化、连接与重连，CPU0 只读 跨核共享状态。
 * 依赖 zf_device_wifi_spi（逐飞库），不修改库内超时。
 */

#include "wifi.h"
#include "wifi_scope.h"
#include "settings.h"
#include "IfxCpu.h"

#define WIFI_RETRY_MS           (5000)  // 未连接时的重试间隔，单位 ms

typedef struct
{
    volatile uint8_t state;         // 当前状态，写端先置 INIT 作为门闩
    volatile uint8_t command_seq;   // CPU0 重连命令序号，CPU1 检测变化
    char version[12];               // 固件版本
    char mac[20];                   // 模块 MAC
    char ip[25];                    // 模块 IP:端口
} wifi_shared_t;

// 共享状态放 CPU0 DSPR（默认 .bss，SRI 地址 0x70000000 段，非缓存）。
// 不能用 .bss.lmubss：它链接到 0x90000000 的 cached 别名，两核 D-cache 不一致，
// CPU1 写入后 CPU0 可能一直读到旧值；__dsync() 只保证写顺序，不刷新 cache。
static wifi_shared_t g_wifi_shared;

static char g_wifi_target_ip[16] = WIFI_TARGET_IP;   // 运行时目标 IP，CPU0 菜单写、CPU1 连接读

#pragma section all "cpu1_dsram"
static uint8_t g_started;               // 1=首次初始化已执行
static uint8_t g_last_command_seq;      // 上次执行的重连命令序号
static uint32_t g_last_retry_ms;        // 上次初始化/重连时刻，单位 ms
#pragma section all restore

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     拷贝字符串到固定长度缓冲区
// 参数说明     dst         目标缓冲区
// 参数说明     size        目标缓冲区字节数，必须大于 0
// 参数说明     src         源字符串，可为 NULL
// 返回参数     void
// 使用示例     wifi_copy_string(buf, sizeof(buf), "abc");
// 备注信息     最多写 size-1 个可打印 ASCII 字符（0x20~0x7E），并保证以 '\0' 结尾；
//              遇到 '\0'、'\r'、'\n' 或非 ASCII 字节立即停止，避免屏幕显示尾部乱码。
//              只在 CPU1 或 CPU0 的只读路径中调用。
// 实现来源     自写：替代 strncpy，保证终止符并过滤不可打印字符
//-------------------------------------------------------------------------------------------------------------------
static void wifi_copy_string(char *dst, uint8_t size, const char *src)
{
    uint8_t i = 0;

    if ((dst == NULL) || (size == 0))
    {
        return;
    }

    if (src != NULL)
    {
        while (i < (uint8_t)(size - 1))
        {
            uint8_t c = (uint8_t)src[i];

            if ((c < 0x20) || (c > 0x7E))
            {
                break;
            }

            dst[i] = (char)c;
            i++;
        }
    }

    dst[i] = '\0';
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     写入共享状态
// 参数说明     state       最终状态
// 参数说明     version     固件版本，NULL 表示写空字符串
// 参数说明     mac         模块 MAC，NULL 表示写空字符串
// 参数说明     ip          模块 IP，NULL 表示写空字符串
// 返回参数     void
// 使用示例     wifi_shared_write(WIFI_STATE_IDLE, wifi_spi_version, wifi_spi_mac_addr, NULL);
// 备注信息     只在 CPU1 调用。先把 state 置 INIT 作为门闩，写字符串后再发布最终状态，
//              CPU0 只在非 INIT 状态读取，避免读到半更新内容。每个阶段用 __dsync() 保证写顺序。
//              传 NULL 会清空对应字段，避免 BSS 未清零时残留随机值。
// 实现来源     自写：跨核共享状态写入 + 逐飞库 wifi_spi_* 字符串
//-------------------------------------------------------------------------------------------------------------------
static void wifi_shared_write(wifi_state_t state, const char *version, const char *mac, const char *ip)
{
    g_wifi_shared.state = (uint8_t)WIFI_STATE_INIT;
    __dsync();

    wifi_copy_string(g_wifi_shared.version, (uint8_t)sizeof(g_wifi_shared.version), version);
    wifi_copy_string(g_wifi_shared.mac, (uint8_t)sizeof(g_wifi_shared.mac), mac);
    wifi_copy_string(g_wifi_shared.ip, (uint8_t)sizeof(g_wifi_shared.ip), ip);

    __dsync();
    g_wifi_shared.state = (uint8_t)state;
    __dsync();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     模块自检
// 参数说明     void
// 返回参数     void
// 使用示例     wifi_init_once();
// 备注信息     只在 CPU1 调用。调用 wifi_spi_init(NULL, NULL) 复位模块并读版本/MAC，
//              不连接热点。成功写 IDLE 和版本/MAC，失败写 FAIL。模块未接时阻塞约 1~2 秒。
// 实现来源     混合：wifi_spi_init（逐飞库）+ 共享状态写入（自写）
//-------------------------------------------------------------------------------------------------------------------
static void wifi_init_once(void)
{
    wifi_shared_write(WIFI_STATE_INIT, NULL, NULL, NULL);

    if (wifi_spi_init(NULL, NULL) != 0)
    {
        wifi_shared_write(WIFI_STATE_FAIL, NULL, NULL, NULL);
        return;
    }

    wifi_shared_write(WIFI_STATE_IDLE, wifi_spi_version, wifi_spi_mac_addr, NULL);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     连接热点与 TCP 服务器
// 参数说明     void
// 返回参数     void
// 使用示例     wifi_connect_once();
// 备注信息     只在 CPU1 调用。先 wifi_spi_init 连热点，再 wifi_spi_socket_connect 连 TCP；
//              连热点最长阻塞 10 秒，连 TCP 最长阻塞 50 秒，绝不放进中断或 CPU0。
//              成功后写 TCP_OK 和模块 IP，失败写 FAIL/IDLE。
//              自动重连受 WIFI_APP_AUTO_CONNECT 控制；CPU0 按 KEY3 请求时也会调用本函数。
// 实现来源     混合：wifi_spi_init / wifi_spi_socket_connect（逐飞库）+ 共享状态写入（自写）
//-------------------------------------------------------------------------------------------------------------------
static void wifi_connect_once(void)
{
    wifi_shared_write(WIFI_STATE_INIT, NULL, NULL, NULL);

    if (wifi_spi_init(WIFI_SSID, WIFI_PASSWORD) != 0)
    {
        wifi_shared_write(WIFI_STATE_FAIL, NULL, NULL, NULL);
        return;
    }

    if (wifi_spi_socket_connect("TCP", g_wifi_target_ip, WIFI_TARGET_PORT, WIFI_LOCAL_PORT) != 0)
    {
        wifi_shared_write(WIFI_STATE_IDLE, wifi_spi_version, wifi_spi_mac_addr, NULL);
        return;
    }

    wifi_shared_write(WIFI_STATE_TCP_OK, wifi_spi_version, wifi_spi_mac_addr, wifi_spi_ip_addr_port);
    wifi_scope_init();      // 绑定逐飞助手接口并配置示波器，只有 CPU1 调用
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 任务
// 参数说明     void
// 返回参数     void
// 使用示例     在 core1_main 的 while (TRUE) 中调用 wifi_task();
// 备注信息     只在 CPU1 调用，必须在 cpu_wait_event_ready() 之后。首次调用会阻塞自检；
//              之后每 5 秒检查一次：宏开启时未连 TCP 就重连，宏关闭时只对 FAIL 重新自检。
//              所有阻塞都留在 CPU1，CPU0 的菜单和后续控制不受影响。
// 实现来源     混合：wifi_spi_*（逐飞库）+ 重试状态机（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_task(void)
{
    uint32_t now;

    if (!g_started)
    {
        g_started = 1;
        g_last_retry_ms = system_getval_ms();
        wifi_init_once();
        return;
    }

    /* TCP 已连接时优先发送示波器数据，不受后面的重试分频影响 */
    if ((wifi_state_t)g_wifi_shared.state == WIFI_STATE_TCP_OK)
    {
        wifi_scope_task();
    }

    /* CPU0 按 KEY3 请求重连：序号变化就执行一次完整连接，不受自动重连宏限制 */
    if (g_wifi_shared.command_seq != g_last_command_seq)
    {
        g_last_command_seq = g_wifi_shared.command_seq;
        g_last_retry_ms = system_getval_ms();
        wifi_connect_once();
        return;
    }

    now = system_getval_ms();
    if ((uint32_t)(now - g_last_retry_ms) < WIFI_RETRY_MS)
    {
        return;
    }

    g_last_retry_ms = now;

#if (WIFI_APP_AUTO_CONNECT != 0)
    if ((wifi_state_t)g_wifi_shared.state != WIFI_STATE_TCP_OK)
    {
        wifi_connect_once();
    }
#else
    if ((wifi_state_t)g_wifi_shared.state == WIFI_STATE_FAIL)
    {
        wifi_init_once();
    }
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取 WiFi 状态快照
// 参数说明     out         输出结构体指针，不能为 NULL
// 返回参数     void
// 使用示例     wifi_status_t status; wifi_get_status(&status);
// 备注信息     只在 CPU0 调用。只读 跨核共享结构体，不调用 WiFi 库、不阻塞。
//              读取时 state 为 INIT 直接返回；拷贝字符串后复查 state，变化则丢弃本次结果，
//              避免与 CPU1 的写入竞争。
// 实现来源     自写：跨核共享状态读取
//-------------------------------------------------------------------------------------------------------------------
void wifi_get_status(wifi_status_t *out)
{
    wifi_state_t state;

    if (out == NULL)
    {
        return;
    }

    state = (wifi_state_t)g_wifi_shared.state;

    if (((uint8_t)state > (uint8_t)WIFI_STATE_FAIL) || (state == WIFI_STATE_INIT))
    {
        out->state = WIFI_STATE_INIT;
        out->version[0] = '\0';
        out->mac[0] = '\0';
        out->ip[0] = '\0';
        return;
    }

    out->state = state;
    wifi_copy_string(out->version, (uint8_t)sizeof(out->version), g_wifi_shared.version);
    wifi_copy_string(out->mac, (uint8_t)sizeof(out->mac), g_wifi_shared.mac);
    wifi_copy_string(out->ip, (uint8_t)sizeof(out->ip), g_wifi_shared.ip);

    __dsync();

    if ((wifi_state_t)g_wifi_shared.state != state)
    {
        out->state = WIFI_STATE_INIT;
        out->version[0] = '\0';
        out->mac[0] = '\0';
        out->ip[0] = '\0';
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     校验 IPv4 字符串
// 参数说明     ip          以 '\0' 结尾的字符串
// 返回参数     uint8_t     1=格式合法，0=非法
// 使用示例     if (wifi_ip_is_valid("192.168.1.100")) { ... }
// 备注信息     只接受 a.b.c.d 四段十进制、每段 0~255，且不允许尾部多余字符。
// 实现来源     自写：sscanf 格式解析
//-------------------------------------------------------------------------------------------------------------------
static uint8_t wifi_ip_is_valid(const char *ip)
{
    unsigned int a;
    unsigned int b;
    unsigned int c;
    unsigned int d;
    char tail;

    if (ip == NULL)
    {
        return 0;
    }

    if (sscanf(ip, "%u.%u.%u.%u%c", &a, &b, &c, &d, &tail) != 4)
    {
        return 0;
    }

    if ((a > 255) || (b > 255) || (c > 255) || (d > 255))
    {
        return 0;
    }

    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 配置初始化
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU0 启动阶段调用 wifi_config_init();
// 备注信息     从 DFlash 参数区加载 WiFi 目标 IP；首次上电写入 wifi.h 里的默认值。
//              内部会调用 settings_init()，可能执行一次 Flash 擦写，只在启动阶段调用。
// 实现来源     混合：settings_init / settings_get（自写 settings 模块）+ 默认配置（自写）
//-------------------------------------------------------------------------------------------------------------------
void wifi_config_init(void)
{
    settings_init(WIFI_TARGET_IP);
    wifi_copy_string(g_wifi_target_ip, (uint8_t)sizeof(g_wifi_target_ip), settings_get()->wifi_target_ip);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置 WiFi 目标 IP
// 参数说明     ip          以 '\0' 结尾的 IP 字符串，格式必须为 a.b.c.d
// 返回参数     void
// 使用示例     wifi_set_target_ip("192.168.1.100");
// 备注信息     只在 CPU0 调用。格式非法时直接忽略；合法时更新运行时 IP 并写入 DFlash。
//              保存约几十毫秒，不要让它在中断或高频循环中执行。
// 实现来源     混合：格式校验（自写）+ settings_set_wifi_ip / settings_save（自写 settings 模块）
//-------------------------------------------------------------------------------------------------------------------
void wifi_set_target_ip(const char *ip)
{
    if (!wifi_ip_is_valid(ip))
    {
        return;
    }

    wifi_copy_string(g_wifi_target_ip, (uint8_t)sizeof(g_wifi_target_ip), ip);
    settings_set_wifi_ip(g_wifi_target_ip);
    settings_save();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取 WiFi 目标 IP
// 参数说明     buf         输出缓冲区
// 参数说明     size        缓冲区字节数
// 返回参数     void
// 使用示例     char ip[16]; wifi_get_target_ip(ip, sizeof(ip));
// 备注信息     拷贝当前运行时目标 IP，保证以 '\0' 结尾；只在 CPU0 菜单显示中使用。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void wifi_get_target_ip(char *buf, uint8_t size)
{
    if (buf == NULL)
    {
        return;
    }

    wifi_copy_string(buf, size, g_wifi_target_ip);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     请求重连 WiFi
// 参数说明     void
// 返回参数     void
// 使用示例     wifi_request_reconnect();
// 备注信息     只在 CPU0 调用。只把共享命令序号加一，不阻塞、不调用 WiFi 库。
//              CPU1 的 wifi_task() 检测到序号变化后执行连热点 + TCP，阻塞只留在 CPU1。
// 实现来源     自写：跨核命令通道
//-------------------------------------------------------------------------------------------------------------------
void wifi_request_reconnect(void)
{
    g_wifi_shared.command_seq++;
    __dsync();
}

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
void wifi_cpu1_boot(void)
{
    g_started = 0;
    g_last_command_seq = 0;
    g_last_retry_ms = 0;

    g_wifi_shared.state = (uint8_t)WIFI_STATE_INIT;
    g_wifi_shared.command_seq = 0;

    __dsync();
}