/*
 * motor.c
 *
 * CYT2BL3 无刷双驱主控侧驱动：UART3 460800，7 字节协议。
 * 0x01 设置左右占空比，0x02 解析驱动板上传的速度。
 */

#include "motor.h"

static uint8_t g_tx_buffer[7];          // 发送缓冲
static uint8_t g_rx_buffer[7];          // 接收缓冲
static uint8_t g_rx_count;              // 接收计数
static volatile motor_data_t g_motor;   // 速度快照
static int16_t g_duty_left;             // 目标占空比
static int16_t g_duty_right;
static uint32_t g_last_send_ms;         // 上次发送时刻
static uint32_t g_last_speed_req_ms;    // 上次 0x02 速度请求时刻
static volatile uint32_t g_last_rx_ms;  // 上次收到速度帧时刻
static uint8_t g_test_active;           // 1=测试运行中
static uint32_t g_test_end_ms;          // 测试运行截止时刻
static uint8_t g_ready;                 // 1=已执行 motor_init

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     打包并发送 0x01 占空比帧
// 参数说明     left        左电机占空比，-10000~10000
// 参数说明     right       右电机占空比，-10000~10000
// 返回参数     void
// 使用示例     内部使用
// 备注信息     7 字节：0xA5 + 0x01 + 左高/低 + 右高/低 + 和校验。
//              只在主循环调用，uart_write_buffer 阻塞约 152us。
// 实现来源     混合：uart_write_buffer（逐飞库）+ 协议打包（自写）
//-------------------------------------------------------------------------------------------------------------------
static void motor_send_duty(int16_t left, int16_t right)
{
    uint8_t i;

    left = (int16_t)(left * MOTOR_LEFT_DIR);
    right = (int16_t)(right * MOTOR_RIGHT_DIR);

    g_tx_buffer[0] = 0xA5;
    g_tx_buffer[1] = 0x01;
    g_tx_buffer[2] = (uint8_t)((uint16_t)left >> 8);
    g_tx_buffer[3] = (uint8_t)((uint16_t)left & 0x00FF);
    g_tx_buffer[4] = (uint8_t)((uint16_t)right >> 8);
    g_tx_buffer[5] = (uint8_t)((uint16_t)right & 0x00FF);
    g_tx_buffer[6] = 0;

    for (i = 0; i < 6; i++)
    {
        g_tx_buffer[6] += g_tx_buffer[i];
    }

    uart_write_buffer(MOTOR_UART, g_tx_buffer, 7);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送 0x02 速度请求帧
// 参数说明     void
// 返回参数     void
// 使用示例     内部使用
// 备注信息     固定帧 0xA5 0x02 00 00 00 00 0xA7；驱动板收到后每 10ms 主动上传速度。
//              只需发送一次，重连后由 motor_init 或手动调用。
// 实现来源     混合：uart_write_buffer（逐飞库）+ 协议打包（自写）
//-------------------------------------------------------------------------------------------------------------------
static void motor_request_speed(void)
{
    g_tx_buffer[0] = 0xA5;
    g_tx_buffer[1] = 0x02;
    g_tx_buffer[2] = 0x00;
    g_tx_buffer[3] = 0x00;
    g_tx_buffer[4] = 0x00;
    g_tx_buffer[5] = 0x00;
    g_tx_buffer[6] = 0xA7;

    uart_write_buffer(MOTOR_UART, g_tx_buffer, 7);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机驱动初始化
// 参数说明     void
// 返回参数     void
// 使用示例     在 CPU0 启动阶段调用 motor_init();
// 备注信息     初始化 UART3（P15_6 TX / P15_7 RX，460800），打开接收中断，
//              发 0 占空比和一次 0x02 速度请求。放到 menu_init() 之前调用。
// 实现来源     混合：uart_init / uart_rx_interrupt / uart_write_buffer（逐飞库）+ 协议打包（自写）
//-------------------------------------------------------------------------------------------------------------------
void motor_init(void)
{
    uart_init(MOTOR_UART, MOTOR_BAUDRATE, MOTOR_TX_PIN, MOTOR_RX_PIN);
    uart_rx_interrupt(MOTOR_UART, 1);

    g_rx_count = 0;
    memset(g_rx_buffer, 0, sizeof(g_rx_buffer));

    g_motor.left_speed = 0;
    g_motor.right_speed = 0;
    g_motor.online = 0;

    g_duty_left = 0;
    g_duty_right = 0;
    g_test_active = 0;
    g_last_send_ms = system_getval_ms();
    g_last_speed_req_ms = g_last_send_ms;
    g_last_rx_ms = g_last_send_ms;

    motor_send_duty(0, 0);
    motor_request_speed();
    g_ready = 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置左右电机占空比
// 参数说明     left        左电机占空比，-10000~10000，负数反转
// 参数说明     right       右电机占空比，-10000~10000，负数反转
// 返回参数     void
// 使用示例     motor_set_duty(500, 500);
// 备注信息     只更新目标值，由 motor_poll() 每 10ms 发送；会清除测试运行标志。
//              只在主循环调用，不要在中断中调用。
// 实现来源     自写：限幅 + 目标保存
//-------------------------------------------------------------------------------------------------------------------
void motor_set_duty(int16_t left, int16_t right)
{
    if (left > MOTOR_DUTY_MAX)
    {
        left = MOTOR_DUTY_MAX;
    }
    else if (left < -MOTOR_DUTY_MAX)
    {
        left = -MOTOR_DUTY_MAX;
    }

    if (right > MOTOR_DUTY_MAX)
    {
        right = MOTOR_DUTY_MAX;
    }
    else if (right < -MOTOR_DUTY_MAX)
    {
        right = -MOTOR_DUTY_MAX;
    }

    g_duty_left = left;
    g_duty_right = right;
    g_test_active = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     测试运行：按占空比运行指定时间后自动停止
// 参数说明     left        左电机占空比，-10000~10000
// 参数说明     right       右电机占空比，-10000~10000
// 参数说明     duration_ms 运行时长，单位 ms
// 返回参数     void
// 使用示例     motor_test_run(500, 500, 2000);
// 备注信息     给 TEST 菜单用。到期后由 motor_poll() 把占空比归零。
//              依赖主循环持续运行 motor_poll()，只在主循环调用。
// 实现来源     自写：目标设置 + 到期时间
//-------------------------------------------------------------------------------------------------------------------
void motor_test_run(int16_t left, int16_t right, uint32_t duration_ms)
{
    motor_set_duty(left, right);
    g_test_end_ms = system_getval_ms() + duration_ms;
    g_test_active = 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机周期任务
// 参数说明     void
// 返回参数     void
// 使用示例     在主循环中调用 motor_poll();
// 备注信息     每 10ms 发送一次 0x01 占空比；测试运行到期自动归零；
//              每 1000ms 重发一次 0x02 速度请求；超过 1000ms 没收到速度帧置 online=0。
//              只在主循环调用；内部 uart_write_buffer 阻塞约 152us。
// 实现来源     混合：uart_write_buffer / system_getval_ms（逐飞库）+ 周期调度与超时（自写）
//-------------------------------------------------------------------------------------------------------------------
void motor_poll(void)
{
    uint32_t now = system_getval_ms();

    if (g_test_active && ((int32_t)(now - g_test_end_ms) >= 0))
    {
        g_duty_left = 0;
        g_duty_right = 0;
        g_test_active = 0;
    }

    if ((uint32_t)(now - g_last_send_ms) >= MOTOR_SEND_PERIOD_MS)
    {
        g_last_send_ms = now;
        motor_send_duty(g_duty_left, g_duty_right);
    }

    if ((uint32_t)(now - g_last_speed_req_ms) >= MOTOR_SPEED_REQUEST_PERIOD_MS)
    {
        g_last_speed_req_ms = now;
        motor_request_speed();
    }

    if ((uint32_t)(now - g_last_rx_ms) > MOTOR_OFFLINE_MS)
    {
        g_motor.online = 0;
    }

}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取电机速度快照
// 参数说明     out         输出结构体指针，不能为 NULL
// 返回参数     void
// 使用示例     motor_data_t data; motor_get_data(&data);
// 备注信息     关中断拷贝，保证左右速度和 online 来自同一次更新。主循环调用。
// 实现来源     自写：中断开关用逐飞库 interrupt_global_disable / interrupt_global_enable
//-------------------------------------------------------------------------------------------------------------------
void motor_get_data(motor_data_t *out)
{
    uint32 primask;

    if (out == NULL)
    {
        return;
    }

    primask = interrupt_global_disable();
    *out = g_motor;
    interrupt_global_enable(primask);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询电机驱动是否已初始化
// 参数说明     void
// 返回参数     uint8_t     1=已执行 motor_init，0=未初始化
// 使用示例     if (motor_is_ready()) { ... }
// 备注信息     只表示初始化流程已执行；通信是否正常看 motor_data_t.online。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
uint8_t motor_is_ready(void)
{
    return g_ready;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取当前目标占空比
// 参数说明     left        输出左轮逻辑占空比，不能为 NULL
// 参数说明     right       输出右轮逻辑占空比，不能为 NULL
// 返回参数     void
// 使用示例     int16_t l, r; motor_get_duty(&l, &r);
// 备注信息     返回的是逻辑方向值（正=车前进），不是发送时按 MOTOR_LEFT_DIR 取反后的值。
//              主循环调用，用于状态页显示。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void motor_get_duty(int16_t *left, int16_t *right)
{
    *left = g_duty_left;
    *right = g_duty_right;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     UART3 接收回调
// 参数说明     void
// 返回参数     void
// 使用示例     在 uart3_rx_isr 中调用 motor_uart_callback();
// 备注信息     一次读空 UART3 RX FIFO，按 0xA5 帧头收 7 字节，校验前 6 字节和，
//              功能字 0x02 时解析左右 int16 大端速度。只能在 UART3 RX 中断中调用。
// 实现来源     混合：uart_query_byte（逐飞库）+ 帧同步、校验与解析（自写）
//-------------------------------------------------------------------------------------------------------------------
void motor_uart_callback(void)
{
    uint8_t data;
    uint8_t i;
    uint8_t sum;

    while (uart_query_byte(MOTOR_UART, &data))
    {
        if (g_rx_count == 0)
        {
            if (data == 0xA5)
            {
                g_rx_buffer[0] = data;
                g_rx_count = 1;
            }
        }
        else
        {
            g_rx_buffer[g_rx_count++] = data;

            if (g_rx_count >= 7)
            {
                sum = 0;
                for (i = 0; i < 6; i++)
                {
                    sum += g_rx_buffer[i];
                }

                if ((sum == g_rx_buffer[6]) && (g_rx_buffer[1] == 0x02))
                {
                    g_motor.left_speed = (int16_t)(((uint16_t)g_rx_buffer[2] << 8) | g_rx_buffer[3]);
                    g_motor.right_speed = (int16_t)(((uint16_t)g_rx_buffer[4] << 8) | g_rx_buffer[5]);
                    g_motor.online = 1;
                    g_last_rx_ms = system_getval_ms();
                }

                g_rx_count = 0;
            }
        }
    }
}
