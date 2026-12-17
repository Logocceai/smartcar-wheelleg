#include "menu.h"
#include "screen.h"
#include "imu.h"
#include "wifi.h"
#include "motor.h"
#include "settings.h"
#include "servo.h"
#include "leg_test.h"
#include "balance.h"
#include "speed_control.h"
#include "turn_control.h"
#include "ins.h"
#include "nav_control.h"
#include "leg_kinematics.h"

#define MENU_ITEM_NONE          (0xFF)  // 无子页
#define MENU_STACK_MAX          (4)     // 返回栈深度
#define MENU_LINE_TITLE         (0)     // 标题行
#define MENU_LINE_FIRST_ITEM    (2)     // 第一项所在行
#define MENU_ITEMS_MAX          (13)    // 一页最多项数（2~14 行）
#define MENU_TICK_DIVIDER       (20)    // 主循环 5ms x 20 = 约 100ms

#define MENU_KEY_UP             (KEY_1) // P20_6
#define MENU_KEY_DOWN           (KEY_2) // P20_7
#define MENU_KEY_OK             (KEY_3) // P11_2
#define MENU_KEY_BACK           (KEY_4) // P11_3

#define MENU_EVENT_UP           (1 << 0)
#define MENU_EVENT_DOWN         (1 << 1)
#define MENU_EVENT_OK           (1 << 2)
#define MENU_EVENT_BACK         (1 << 3)
#define MENU_EVENT_UP_LONG      (1 << 4)
#define MENU_EVENT_DOWN_LONG    (1 << 5)
#define MENU_EVENT_OK_LONG      (1 << 6)

#define MENU_KEY_LONG_DELAY     (50)    // 50 x 10ms = 500ms，叠加库的 1s 长按 = 约 1.5s
#define MENU_KEY_LONG_REPEAT    (50)    // 50 x 10ms = 500ms，长按后每 500ms 触发一次

typedef enum
{
    MENU_ITEM_SUBMENU = 0,  // 进入子页
    MENU_ITEM_ACTION        // 执行动作
} menu_item_type_t;

typedef struct
{
    const char *name;
    menu_item_type_t type;
    uint8_t child_page;     // 子页索引，MENU_ITEM_NONE 表示无
    void (*action)(void);
} menu_item_t;

typedef struct
{
    const char *title;
    const menu_item_t *items;
    uint8_t count;
    void (*draw)(void);             // 自定义整页绘制，NULL 走默认列表
    void (*tick)(void);             // 周期刷新，NULL 不刷新
    void (*ok_action)(void);        // count==0 页面按 KEY3 时的动作，NULL 忽略
    uint8_t (*key_handler)(uint8_t event);  // 自定义按键处理，返回 1 表示已处理
} menu_page_t;

enum
{
    PAGE_ROOT = 0,
    PAGE_IMU,
    PAGE_WIFI,          // WiFi 列表
    PAGE_WIFI_STATUS,   // WiFi 状态详情
    PAGE_WIFI_IP,       // WiFi 目标 IP 编辑
    PAGE_MOTOR,         // 电机控制列表
    PAGE_MOTOR_PARAM,   // 电机参数
    PAGE_MOTOR_STATUS,  // 电机状态
    PAGE_INS,           // 惯导测试页
    PAGE_CONTROL,       // 控制根页：BalanceLoop / SpeedLoop
    PAGE_CONTROL_BALANCE,// 平衡环列表
    PAGE_CONTROL_SPEED, // 速度环列表
    PAGE_CONTROL_STATUS,// 平衡状态
    PAGE_CONTROL_PARAM, // 平衡参数
    PAGE_CONTROL_SPEED_STATUS,// 速度环状态
    PAGE_CONTROL_SPEED_PARAM, // 速度环参数
    PAGE_CONTROL_TURN,        // 转向环列表
    PAGE_CONTROL_TURN_STATUS, // 转向环状态
    PAGE_CONTROL_TURN_PARAM,  // 转向环参数
    PAGE_CONTROL_DRIVING,     // 整车行驶测试列表
    PAGE_CONTROL_DRIVING_STATUS, // 整车行驶状态
    PAGE_CONTROL_DRIVING_TARGET, // 目标点参数
    PAGE_WHEEL_LEG,     // 轮腿功能列表
    PAGE_WHEEL_LEG_SEQ, // 四条腿依次测试
    PAGE_WHEEL_LEG_PAIR,// 左右两两测试
    PAGE_WHEEL_LEG_TRIM,// 零偏纠正
    PAGE_TEST,          // 测试菜单（Servo / Wheel）
    PAGE_TEST_SERVO,    // 舵机测试
    PAGE_TEST_WHEEL,    // 轮子开环测试
    PAGE_ABOUT,
    PAGE_COUNT
};

static void menu_about_draw(void);
static void menu_imu_draw(void);
static void menu_imu_tick(void);
static uint8_t menu_imu_key(uint8_t event);
static void menu_ins_draw(void);
static void menu_ins_tick(void);
static uint8_t menu_ins_key(uint8_t event);
static void menu_go_back(void);
static void menu_wifi_list_tick(void);
static void menu_wifi_draw(void);
static void menu_wifi_tick(void);
static void menu_wifi_ip_draw(void);
static void menu_wifi_ip_tick(void);
static uint8_t menu_wifi_ip_key(uint8_t event);
static void menu_test_left_forward(void);
static void menu_test_right_forward(void);
static void menu_test_both_forward(void);
static void menu_test_both_reverse(void);
static void menu_test_stop(void);
static void menu_test_tick(void);
static uint8_t menu_test_key(uint8_t event);
static void menu_servo_draw(void);
static void menu_servo_tick(void);
static uint8_t menu_servo_key(uint8_t event);
static void menu_servo_trim_draw(void);
static void menu_servo_trim_tick(void);
static uint8_t menu_servo_trim_key(uint8_t event);
static void menu_leg_seq_draw(void);
static void menu_leg_pair_draw(void);
static void menu_leg_test_tick(void);
static uint8_t menu_leg_test_key(uint8_t event);
static void menu_control_start(void);
static void menu_control_stop(void);
static void menu_control_draw(void);
static void menu_control_tick(void);
static uint8_t menu_control_key(uint8_t event);
static void menu_balance_loop_draw(void);
static uint8_t menu_balance_loop_key(uint8_t event);
static void menu_speed_forward(void);
static void menu_speed_stop(void);
static void menu_speed_loop_tick(void);
static uint8_t menu_speed_loop_key(uint8_t event);
static void menu_control_status_draw(void);
static void menu_control_status_tick(void);
static void menu_control_param_draw(void);
static void menu_control_param_tick(void);
static void menu_control_param_step(int8_t dir, uint8_t long_step);
static uint8_t menu_control_param_key(uint8_t event);
static void menu_speed_status_draw(void);
static void menu_speed_status_tick(void);
static void menu_speed_param_draw(void);
static void menu_speed_param_tick(void);
static void menu_speed_param_step(int8_t dir, uint8_t long_step);
static uint8_t menu_speed_param_key(uint8_t event);
static void menu_turn_start(void);
static void menu_turn_stop(void);
static void menu_turn_loop_tick(void);
static uint8_t menu_turn_loop_key(uint8_t event);
static void menu_turn_status_draw(void);
static void menu_turn_status_tick(void);
static void menu_turn_param_draw(void);
static void menu_turn_param_tick(void);
static void menu_turn_param_step(int8_t dir, uint8_t long_step);
static uint8_t menu_turn_param_key(uint8_t event);
static void menu_driving_start(void);
static void menu_driving_stop(void);
static void menu_driving_tick(void);
static uint8_t menu_driving_key(uint8_t event);
static void menu_driving_status_draw(void);
static void menu_driving_status_tick(void);
static void menu_driving_target_draw(void);
static void menu_driving_target_tick(void);
static void menu_driving_target_step(int8_t dir, uint8_t long_step);
static uint8_t menu_driving_target_key(uint8_t event);
static void menu_motor_start(void);
static void menu_motor_pause(void);
static void menu_motor_list_tick(void);
static uint8_t menu_motor_list_key(uint8_t event);
static void menu_motor_param_draw(void);
static void menu_motor_param_tick(void);
static void menu_motor_param_step(int16_t step);
static uint8_t menu_motor_param_key(uint8_t event);
static void menu_motor_status_draw(void);
static void menu_motor_status_tick(void);

static const menu_item_t root_items[] =
{
    {"Control", MENU_ITEM_SUBMENU, PAGE_CONTROL, NULL},
    {"WiFi",  MENU_ITEM_SUBMENU, PAGE_WIFI,  NULL},
    {"WheelLeg", MENU_ITEM_SUBMENU, PAGE_WHEEL_LEG, NULL},
    {"Motor", MENU_ITEM_SUBMENU, PAGE_MOTOR, NULL},
    {"INS",   MENU_ITEM_SUBMENU, PAGE_INS,   NULL},
    {"TEST",  MENU_ITEM_SUBMENU, PAGE_TEST,  NULL},
    {"IMU",   MENU_ITEM_SUBMENU, PAGE_IMU,   NULL},
    {"About", MENU_ITEM_SUBMENU, PAGE_ABOUT, NULL},
};

static const menu_item_t wifi_items[] =
{
    {"Status",    MENU_ITEM_SUBMENU, PAGE_WIFI_STATUS, NULL},
    {"Set IP",    MENU_ITEM_SUBMENU, PAGE_WIFI_IP,     NULL},
    {"Reconnect", MENU_ITEM_ACTION,  MENU_ITEM_NONE,   wifi_request_reconnect},
};

static const menu_item_t motor_items[] =
{
    {"Parameter", MENU_ITEM_SUBMENU, PAGE_MOTOR_PARAM,  NULL},
    {"Status",    MENU_ITEM_SUBMENU, PAGE_MOTOR_STATUS, NULL},
    {"Start",     MENU_ITEM_ACTION,  MENU_ITEM_NONE,    menu_motor_start},
    {"Pause",     MENU_ITEM_ACTION,  MENU_ITEM_NONE,    menu_motor_pause},
};

static const menu_item_t control_items[] =
{
    {"Driving",     MENU_ITEM_SUBMENU, PAGE_CONTROL_DRIVING, NULL},
    {"BalanceLoop", MENU_ITEM_SUBMENU, PAGE_CONTROL_BALANCE, NULL},
    {"SpeedLoop",   MENU_ITEM_SUBMENU, PAGE_CONTROL_SPEED,   NULL},
    {"TurnLoop",    MENU_ITEM_SUBMENU, PAGE_CONTROL_TURN,    NULL},
};

static const menu_item_t balance_loop_items[] =
{
    {"Start",  MENU_ITEM_ACTION,  MENU_ITEM_NONE,      menu_control_start},
    {"Stop",   MENU_ITEM_ACTION,  MENU_ITEM_NONE,      menu_control_stop},
    {"Status", MENU_ITEM_SUBMENU, PAGE_CONTROL_STATUS, NULL},
    {"Param",  MENU_ITEM_SUBMENU, PAGE_CONTROL_PARAM,  NULL},
};

static const menu_item_t speed_loop_items[] =
{
    {"Forward", MENU_ITEM_ACTION,  MENU_ITEM_NONE,            menu_speed_forward},
    {"Stop",    MENU_ITEM_ACTION,  MENU_ITEM_NONE,            menu_speed_stop},
    {"Status",  MENU_ITEM_SUBMENU, PAGE_CONTROL_SPEED_STATUS, NULL},
    {"Param",   MENU_ITEM_SUBMENU, PAGE_CONTROL_SPEED_PARAM,  NULL},
};

static const menu_item_t turn_loop_items[] =
{
    {"Start",  MENU_ITEM_ACTION,  MENU_ITEM_NONE,           menu_turn_start},
    {"Stop",   MENU_ITEM_ACTION,  MENU_ITEM_NONE,           menu_turn_stop},
    {"Status", MENU_ITEM_SUBMENU, PAGE_CONTROL_TURN_STATUS, NULL},
    {"Param",  MENU_ITEM_SUBMENU, PAGE_CONTROL_TURN_PARAM,  NULL},
};

static const menu_item_t driving_items[] =
{
    {"Start",  MENU_ITEM_ACTION,  MENU_ITEM_NONE,             menu_driving_start},
    {"Stop",   MENU_ITEM_ACTION,  MENU_ITEM_NONE,             menu_driving_stop},
    {"Target", MENU_ITEM_SUBMENU, PAGE_CONTROL_DRIVING_TARGET, NULL},
    {"Status", MENU_ITEM_SUBMENU, PAGE_CONTROL_DRIVING_STATUS, NULL},
};

static const menu_item_t wheel_leg_items[] =
{
    {"Seq Test",  MENU_ITEM_SUBMENU, PAGE_WHEEL_LEG_SEQ,  NULL},
    {"Pair Test", MENU_ITEM_SUBMENU, PAGE_WHEEL_LEG_PAIR, NULL},
    {"Trim",      MENU_ITEM_SUBMENU, PAGE_WHEEL_LEG_TRIM, NULL},
};

static const menu_item_t test_menu_items[] =
{
    {"Servo Test", MENU_ITEM_SUBMENU, PAGE_TEST_SERVO, NULL},
    {"Wheel Test", MENU_ITEM_SUBMENU, PAGE_TEST_WHEEL, NULL},
};

static const menu_item_t wheel_test_items[] =
{
    {"BUTTON1 L+15%",   MENU_ITEM_ACTION, MENU_ITEM_NONE, menu_test_left_forward},
    {"BUTTON2 R+15%",   MENU_ITEM_ACTION, MENU_ITEM_NONE, menu_test_right_forward},
    {"BUTTON3 Both+15%", MENU_ITEM_ACTION, MENU_ITEM_NONE, menu_test_both_forward},
    {"BUTTON4 Both-15%", MENU_ITEM_ACTION, MENU_ITEM_NONE, menu_test_both_reverse},
    {"BUTTON5 Stop",    MENU_ITEM_ACTION, MENU_ITEM_NONE, menu_test_stop},
};

static const menu_page_t menu_pages[PAGE_COUNT] =
{
    {"WheelLeg", root_items, 8, NULL, NULL, NULL, NULL},
    {"IMU", NULL, 0, menu_imu_draw, menu_imu_tick, NULL, menu_imu_key},
    {"WiFi", wifi_items, 3, NULL, menu_wifi_list_tick, NULL, NULL},
    {"WiFi Status", NULL, 0, menu_wifi_draw, menu_wifi_tick, NULL, NULL},
    {"Set Target IP", NULL, 0, menu_wifi_ip_draw, menu_wifi_ip_tick, NULL, menu_wifi_ip_key},
    {"Motor", motor_items, 4, NULL, menu_motor_list_tick, NULL, menu_motor_list_key},
    {"Motor Parameter", NULL, 0, menu_motor_param_draw, menu_motor_param_tick, NULL, menu_motor_param_key},
    {"Motor Status", NULL, 0, menu_motor_status_draw, menu_motor_status_tick, NULL, NULL},
    {"INS", NULL, 0, menu_ins_draw, menu_ins_tick, NULL, menu_ins_key},
    {"Control", control_items, 4, menu_control_draw, menu_control_tick, NULL, menu_control_key},
    {"BalanceLoop", balance_loop_items, 4, menu_balance_loop_draw, menu_control_tick, NULL, menu_balance_loop_key},
    {"SpeedLoop", speed_loop_items, 4, NULL, menu_speed_loop_tick, NULL, menu_speed_loop_key},
    {"Control Status", NULL, 0, menu_control_status_draw, menu_control_status_tick, NULL, NULL},
    {"Control Param", NULL, 0, menu_control_param_draw, menu_control_param_tick, NULL, menu_control_param_key},
    {"Speed Status", NULL, 0, menu_speed_status_draw, menu_speed_status_tick, NULL, NULL},
    {"Speed Param", NULL, 0, menu_speed_param_draw, menu_speed_param_tick, NULL, menu_speed_param_key},
    {"TurnLoop", turn_loop_items, 4, NULL, menu_turn_loop_tick, NULL, menu_turn_loop_key},
    {"Turn Status", NULL, 0, menu_turn_status_draw, menu_turn_status_tick, NULL, NULL},
    {"Turn Param", NULL, 0, menu_turn_param_draw, menu_turn_param_tick, NULL, menu_turn_param_key},
    {"Driving", driving_items, 4, NULL, menu_driving_tick, NULL, menu_driving_key},
    {"Drive Status", NULL, 0, menu_driving_status_draw, menu_driving_status_tick, NULL, NULL},
    {"Drive Target", NULL, 0, menu_driving_target_draw, menu_driving_target_tick, NULL, menu_driving_target_key},
    {"WheelLeg", wheel_leg_items, 3, NULL, NULL, NULL, NULL},
    {"Seq Test", NULL, 0, menu_leg_seq_draw, menu_leg_test_tick, NULL, menu_leg_test_key},
    {"Pair Test", NULL, 0, menu_leg_pair_draw, menu_leg_test_tick, NULL, menu_leg_test_key},
    {"Trim", NULL, 0, menu_servo_trim_draw, menu_servo_trim_tick, NULL, menu_servo_trim_key},
    {"TEST", test_menu_items, 2, NULL, NULL, NULL, NULL},
    {"Servo Test", NULL, 0, menu_servo_draw, menu_servo_tick, NULL, menu_servo_key},
    {"Wheel Test", wheel_test_items, 5, NULL, menu_test_tick, NULL, menu_test_key},
    {"About", NULL, 0, menu_about_draw, NULL, NULL, NULL},
};

static const char *const acc_label[3]  = {"AX", "AY", "AZ"};
static const char *const gyro_label[3] = {"GX", "GY", "GZ"};
static const char *const imu_angle_label[3] = {"YAW", "PIT", "ROL"};

static uint8_t current_page;
static uint8_t current_index;
static uint8_t page_stack[MENU_STACK_MAX];
static uint8_t index_stack[MENU_STACK_MAX];
static uint8_t stack_top;
static volatile uint8_t menu_event;

static uint8_t g_ip_edit[4];        // IP 编辑中的四段值
static uint8_t g_ip_segment;        // 当前编辑段 0~3
static uint8_t g_long_delay[2];     // 长按延迟计数 0=UP 1=DOWN
static uint8_t g_long_repeat[2];    // 长按重复节流
static uint8_t g_ok_long_delay;     // KEY3 长按延迟计数
static uint8_t g_ok_long_used;      // KEY3 长按本次已触发
static int16_t g_motor_param_duty = SETTINGS_MOTOR_DUTY_DEFAULT;  // 电机速度参数
static uint8_t g_motor_run;         // 1=Start 已运行，Pause/退出清零
static uint8_t g_servo_channel;     // Servo Test 当前通道 0~3
static uint8_t g_trim_channel;      // Servo Trim 当前通道 0~3
static balance_param_t g_control_param; // Balance Param 编辑副本
static speed_control_param_t g_speed_param; // Speed Param 编辑副本
static turn_control_param_t g_turn_param;   // Turn Param 编辑副本
static nav_point_t g_target_point;          // 正在编辑的目标点
static uint8_t g_target_mode;               // 0=目标点列表 1=点编辑
static uint8_t g_target_edit_index;         // 编辑中的目标点序号
static uint8_t g_target_field;              // 点编辑字段 0=X 1=Y 2=R 3=Delete
static uint8_t g_control_param_index;   // 平衡参数字段 0~6
static uint8_t g_speed_param_index;     // 速度参数字段 0~4
static uint8_t g_turn_param_index;      // 转向参数字段 0~9

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     About 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 About 时调用
// 备注信息     只读页，显示工程名和平台，KEY4 返回。
// 实现来源     自写：screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_about_draw(void)
{
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "About");
    screen_show_line(2, "WheelLeg");
    screen_show_line(3, "TC377 300MHz");
    screen_show_line(14, "KEY4: Back");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     menu_imu_draw();
// 备注信息     清屏、画标题，并立即刷新一次数值。SPI 写屏阻塞，只能主循环调用。
// 实现来源     自写：调用 screen_* 与本文件 menu_imu_tick
//-------------------------------------------------------------------------------------------------------------------
static void menu_imu_draw(void)
{
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "IMU");
    screen_show_line(14, "K3:Zero K3L:Cal");
    menu_imu_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU 页数值刷新
// 参数说明     void
// 返回参数     void
// 使用示例     menu_imu_tick();
// 备注信息     按行增量刷新 3 轴加速度、3 轴角速度和姿态角，约 10Hz 调用。
//              校准中显示 IMU CALIBRATING，初始化失败显示 IMU INIT FAIL。
//              不要在中断中调用。
// 实现来源     自写：imu_get_data + screen_*，不直接调用逐飞库
//-------------------------------------------------------------------------------------------------------------------
static void menu_imu_tick(void)
{
    imu_data_t data;
    char text[16];
    float angles[3];
    uint8_t i;
    uint8_t line;
    uint16_t y;

    imu_get_data(&data);

    if (!data.ready)
    {
        screen_clear_line(2);
        if (data.calibrating)
        {
            screen_show_line(2, "IMU CALIBRATING");
        }
        else
        {
            screen_show_line(2, "IMU INIT FAIL");
        }
        return;
    }

    for (i = 0; i < 3; i++)
    {
        line = (uint8_t)(MENU_LINE_FIRST_ITEM + i);
        y = (uint16_t)(line * 16);

        screen_clear_line(line);
        screen_show_at(0, y, acc_label[i]);
        screen_show_float_at(32, y, data.acc[i], 3, 2);
        screen_show_at(104, y, "m/s2");
    }

    for (i = 0; i < 3; i++)
    {
        line = (uint8_t)(MENU_LINE_FIRST_ITEM + 3 + i);
        y = (uint16_t)(line * 16);

        screen_clear_line(line);
        screen_show_at(0, y, gyro_label[i]);
        screen_show_float_at(32, y, data.gyro[i], 4, 1);
        screen_show_at(112, y, "dps");
    }

    angles[0] = data.yaw;
    angles[1] = data.pitch;
    angles[2] = data.roll;

    for (i = 0; i < 3; i++)
    {
        line = (uint8_t)(MENU_LINE_FIRST_ITEM + 6 + i);
        y = (uint16_t)(line * 16);

        screen_clear_line(line);
        screen_show_at(0, y, imu_angle_label[i]);
        screen_show_float_at(32, y, angles[i], 4, 1);
        screen_show_at(112, y, "deg");
    }

    screen_clear_line(12);
    snprintf(text, sizeof(text), "BIAS:%s", data.bias_valid ? "OK" : "--");
    screen_show_line(12, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU 页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     短按 KEY3 调用 imu_yaw_zero() 把当前航向清零；
//              长按 KEY3 在静止时启动陀螺零偏校准并自动保存到 Flash；
//              平衡运行中拒绝校准，避免中途失能；其余按键交给默认页面处理。
// 实现来源     混合：imu_yaw_zero / imu_calibrate_start（自写 IMU 模块）+ 菜单按键处理（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_imu_key(uint8_t event)
{
    balance_status_t bst;

    if (event & MENU_EVENT_OK_LONG)
    {
        balance_get_status(&bst);
        if (!bst.enabled)
        {
            imu_calibrate_start();
            menu_imu_tick();
        }
        return 1;
    }

    if (event & MENU_EVENT_OK)
    {
        imu_yaw_zero();
        menu_imu_tick();
        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 状态转显示文本
// 参数说明     state       WiFi 状态
// 返回参数     const char * 固定字符串，不需要释放
// 使用示例     screen_show_at(48, 32, menu_wifi_state_text(status.state));
// 备注信息     屏幕字库只有 ASCII，返回英文短文本；未知状态按 INIT 处理。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static const char *menu_wifi_state_text(wifi_state_t state)
{
    switch (state)
    {
        case WIFI_STATE_IDLE:
            return "IDLE";
        case WIFI_STATE_TCP_OK:
            return "TCP OK";
        case WIFI_STATE_FAIL:
            return "FAIL";
        case WIFI_STATE_INIT:
        default:
            return "INIT";
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     menu_wifi_draw();
// 备注信息     清屏、画标题，并立即刷新一次状态。SPI 写屏阻塞，只能主循环调用。
// 实现来源     自写：调用 screen_* 与本文件 menu_wifi_tick
//-------------------------------------------------------------------------------------------------------------------
static void menu_wifi_draw(void)
{
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "WiFi Status");
    menu_wifi_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 页状态刷新
// 参数说明     void
// 返回参数     void
// 使用示例     menu_wifi_tick();
// 备注信息     读取 CPU1 写入的共享快照并增量刷新，约 10Hz 调用。
//              State 行在未连接（INIT/IDLE/FAIL）时以 1 秒周期黑白交替；TCP OK 时常亮。
//              不调用 WiFi 库、不阻塞；版本/MAC/IP 为空时显示 "--"。
// 实现来源     自写：wifi_get_status + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_wifi_tick(void)
{
    static uint8_t blink_divider = 0;
    static uint8_t blink_on = 0;
    wifi_status_t status;
    char state_text[32];
    char target[16];
    const char *text;

    blink_divider++;
    if (blink_divider >= 10)        // 10 x 100ms = 1s
    {
        blink_divider = 0;
        blink_on = !blink_on;
    }

    wifi_get_status(&status);

    snprintf(state_text, sizeof(state_text), "State: %s", menu_wifi_state_text(status.state));

    if (status.state == WIFI_STATE_TCP_OK)
    {
        screen_clear_line(2);
        screen_show_line(2, state_text);
    }
    else if (blink_on)
    {
        screen_show_line_highlight(2, state_text);
    }
    else
    {
        screen_clear_line(2);
        screen_show_line(2, state_text);
    }

    text = (status.version[0] != '\0') ? status.version : "--";
    screen_clear_line(4);
    screen_show_at(0, 64, "Ver :");
    screen_show_at(48, 64, text);

    text = (status.mac[0] != '\0') ? status.mac : "--";
    screen_clear_line(5);
    screen_show_at(0, 80, "MAC :");
    screen_show_at(48, 80, text);

    text = (status.ip[0] != '\0') ? status.ip : "--";
    screen_clear_line(6);
    screen_show_at(0, 96, "IP  :");
    screen_show_at(48, 96, text);

    wifi_get_target_ip(target, (uint8_t)sizeof(target));
    screen_clear_line(7);
    screen_show_at(0, 112, "Target:");
    screen_show_at(56, 112, target);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 列表页状态行刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 WiFi 列表页 tick 中调用
// 备注信息     在列表底部第 14 行显示当前 WiFi 状态，列表项只占第 2~4 行，不冲突。
// 实现来源     自写：wifi_get_status + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_wifi_list_tick(void)
{
    wifi_status_t status;
    char text[32];

    wifi_get_status(&status);
    snprintf(text, sizeof(text), "State: %s", menu_wifi_state_text(status.state));

    screen_clear_line(14);
    screen_show_line(14, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 目标 IP 编辑页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 Set Target IP 页时调用
// 备注信息     从当前目标 IP 解析四段值，重置到第 0 段并刷新。
// 实现来源     混合：wifi_get_target_ip（自写 wifi 模块）+ sscanf（标准库）+ screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_wifi_ip_draw(void)
{
    char ip[16];
    unsigned int a;
    unsigned int b;
    unsigned int c;
    unsigned int d;

    wifi_get_target_ip(ip, (uint8_t)sizeof(ip));

    if (sscanf(ip, "%u.%u.%u.%u", &a, &b, &c, &d) == 4)
    {
        g_ip_edit[0] = (uint8_t)a;
        g_ip_edit[1] = (uint8_t)b;
        g_ip_edit[2] = (uint8_t)c;
        g_ip_edit[3] = (uint8_t)d;
    }

    g_ip_segment = 0;

    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Set Target IP");
    menu_wifi_ip_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 目标 IP 编辑页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     进入页面和每次按键后调用
// 备注信息     当前编辑段用方括号标出；第 4、5 行显示按键提示。
// 实现来源     自写：snprintf + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_wifi_ip_tick(void)
{
    char text[40];

    snprintf(text, sizeof(text), "IP: %s%u%s.%s%u%s.%s%u%s.%s%u%s",
             (g_ip_segment == 0) ? "[" : "", (unsigned int)g_ip_edit[0], (g_ip_segment == 0) ? "]" : "",
             (g_ip_segment == 1) ? "[" : "", (unsigned int)g_ip_edit[1], (g_ip_segment == 1) ? "]" : "",
             (g_ip_segment == 2) ? "[" : "", (unsigned int)g_ip_edit[2], (g_ip_segment == 2) ? "]" : "",
             (g_ip_segment == 3) ? "[" : "", (unsigned int)g_ip_edit[3], (g_ip_segment == 3) ? "]" : "");

    screen_clear_line(2);
    screen_show_line(2, text);

    screen_clear_line(4);
    screen_show_line(4, "KEY1/2: +/-  KEY3: Next");

    screen_clear_line(5);
    screen_show_line(5, "KEY4: Save");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     WiFi 目标 IP 编辑页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     KEY1/KEY2 调当前段 0~255，KEY3 切换段，KEY4 保存并返回。
//              保存会写 DFlash，耗时几十毫秒，只允许在主循环调用。
// 实现来源     混合：wifi_set_target_ip（自写 wifi 模块）+ 菜单导航（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_wifi_ip_key(uint8_t event)
{
    char ip[16];

    if (event & MENU_EVENT_UP)
    {
        g_ip_edit[g_ip_segment]++;
        menu_wifi_ip_tick();
        return 1;
    }

    if (event & MENU_EVENT_UP_LONG)
    {
        g_ip_edit[g_ip_segment] = (uint8_t)(g_ip_edit[g_ip_segment] + 10);
        menu_wifi_ip_tick();
        return 1;
    }

    if (event & MENU_EVENT_DOWN)
    {
        g_ip_edit[g_ip_segment]--;
        menu_wifi_ip_tick();
        return 1;
    }

    if (event & MENU_EVENT_DOWN_LONG)
    {
        g_ip_edit[g_ip_segment] = (uint8_t)(g_ip_edit[g_ip_segment] - 10);
        menu_wifi_ip_tick();
        return 1;
    }

    if (event & MENU_EVENT_OK)
    {
        g_ip_segment = (uint8_t)((g_ip_segment + 1) % 4);
        menu_wifi_ip_tick();
        return 1;
    }

    if (event & MENU_EVENT_BACK)
    {
        snprintf(ip, sizeof(ip), "%u.%u.%u.%u",
                 (unsigned int)g_ip_edit[0], (unsigned int)g_ip_edit[1],
                 (unsigned int)g_ip_edit[2], (unsigned int)g_ip_edit[3]);

        screen_clear_line(14);
        screen_show_line(14, "Saving...");
        wifi_set_target_ip(ip);
        menu_go_back();
        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TEST 按钮：左轮正转 15%
// 参数说明     void
// 返回参数     void
// 使用示例     由 TEST 菜单项调用
// 备注信息     占空比 1500（15%），运行 2 秒后由 motor_poll() 自动归零。
// 实现来源     混合：motor_test_run（自写电机模块）+ 菜单动作（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_test_left_forward(void)
{
    balance_stop();
    motor_test_run(1500, 0, 2000);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TEST 按钮：右轮正转 15%
// 参数说明     void
// 返回参数     void
// 使用示例     由 TEST 菜单项调用
// 备注信息     占空比 1500（15%），运行 2 秒后自动归零。
// 实现来源     混合：motor_test_run（自写电机模块）+ 菜单动作（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_test_right_forward(void)
{
    balance_stop();
    motor_test_run(0, 1500, 2000);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TEST 按钮：双轮正转 15%
// 参数说明     void
// 返回参数     void
// 使用示例     由 TEST 菜单项调用
// 备注信息     占空比 1500（15%），运行 2 秒后自动归零。
// 实现来源     混合：motor_test_run（自写电机模块）+ 菜单动作（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_test_both_forward(void)
{
    balance_stop();
    motor_test_run(1500, 1500, 2000);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TEST 按钮：双轮反转 15%
// 参数说明     void
// 返回参数     void
// 使用示例     由 TEST 菜单项调用
// 备注信息     占空比 -1500（15%），运行 2 秒后自动归零。
// 实现来源     混合：motor_test_run（自写电机模块）+ 菜单动作（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_test_both_reverse(void)
{
    balance_stop();
    motor_test_run(-1500, -1500, 2000);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TEST 按钮：立即停止
// 参数说明     void
// 返回参数     void
// 使用示例     由 TEST 菜单项调用
// 备注信息     直接发 0 占空比，并取消耗时运行标志。
// 实现来源     混合：motor_set_duty（自写电机模块）+ 菜单动作（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_test_stop(void)
{
    balance_stop();
    motor_set_duty(0, 0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TEST 页状态刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 TEST 页 tick 中调用
// 备注信息     第 14 行显示左右速度和 online，列表 5 项只占第 2~6 行。
// 实现来源     自写：motor_get_data + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_test_tick(void)
{
    motor_data_t data;
    char text[32];

    motor_get_data(&data);
    snprintf(text, sizeof(text), "L:%d R:%d ON:%u",
             (int)data.left_speed, (int)data.right_speed, (unsigned int)data.online);

    screen_clear_line(14);
    screen_show_line(14, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TEST 页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     只处理 BACK：先发 0 占空比再返回；UP/DOWN/OK 返回 0，交给默认列表导航。
// 实现来源     混合：motor_set_duty（自写电机模块）+ menu_go_back（自写菜单）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_test_key(uint8_t event)
{
    if (event & MENU_EVENT_BACK)
    {
        motor_set_duty(0, 0);
        menu_go_back();
        return 1;
    }

    return 0;
}

static const char *const servo_label[SERVO_COUNT] = {"LF", "RF", "LB", "RB"};

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Servo Test 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 Servo Test 页时由菜单框架调用
// 备注信息     清屏并画出四路角度、当前通道和按键提示；
//              进入页面时通道回到 0、长按标志清零。
// 实现来源     混合：screen_*（自写屏幕封装）+ servo_get_angle（自写舵机模块）
//-------------------------------------------------------------------------------------------------------------------
static void menu_servo_draw(void)
{
    balance_stop();
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Servo Test");
    g_servo_channel = 0;
    menu_servo_tick();
    screen_clear_line(14);
    screen_show_line(14, "K1/2:2/10 K3:CH K4:CEN");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Servo Test 页数值刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Servo Test 页 tick 中调用
// 备注信息     只刷新第 2~4 行，约 100 ms 一次；显示的是命令角度。
// 实现来源     自写：servo_get_angle + screen_clear_line/screen_show_line
//-------------------------------------------------------------------------------------------------------------------
static void menu_servo_tick(void)
{
    char text[32];

    snprintf(text, sizeof(text), "LF:%3d RF:%3d",
             (int)(servo_get_angle(SERVO_LF) + 0.5f),
             (int)(servo_get_angle(SERVO_RF) + 0.5f));
    screen_clear_line(2);
    screen_show_line(2, text);

    snprintf(text, sizeof(text), "LB:%3d RB:%3d",
             (int)(servo_get_angle(SERVO_LB) + 0.5f),
             (int)(servo_get_angle(SERVO_RB) + 0.5f));
    screen_clear_line(3);
    screen_show_line(3, text);

    snprintf(text, sizeof(text), "CH:%s", servo_label[g_servo_channel]);
    screen_clear_line(4);
    screen_show_line(4, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Servo Test 页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     KEY1/KEY2 短按 -/+2 度，长按连续 -/+8 度，
//              一次完整长按总变化 10 度；长按重复事件只执行一次。
//              KEY3 切通道，KEY4 四路回中并返回 TEST。
// 实现来源     混合：servo_set_angle/servo_center_all（自写舵机模块）
//              + menu_go_back（自写菜单）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_servo_key(uint8_t event)
{
    servo_id_enum id = (servo_id_enum)g_servo_channel;

    if (event & MENU_EVENT_UP)
    {
        servo_set_angle(id, servo_get_angle(id) - 2.0f);
    }

    if (event & MENU_EVENT_UP_LONG)
    {
        servo_set_angle(id, servo_get_angle(id) - 8.0f);
    }

    if (event & MENU_EVENT_DOWN)
    {
        servo_set_angle(id, servo_get_angle(id) + 2.0f);
    }

    if (event & MENU_EVENT_DOWN_LONG)
    {
        servo_set_angle(id, servo_get_angle(id) + 8.0f);
    }

    if (event & MENU_EVENT_OK)
    {
        g_servo_channel = (uint8_t)((g_servo_channel + 1) % SERVO_COUNT);
    }

    if (event & MENU_EVENT_BACK)
    {
        servo_center_all();
        menu_go_back();
        return 1;
    }

    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     零偏值格式化为带符号文本
// 参数说明     buf         输出缓冲
// 参数说明     len         缓冲长度
// 参数说明     trim        零偏，单位度
// 返回参数     void
// 使用示例     menu_servo_trim_text(text, sizeof(text), servo_get_trim(SERVO_LF));
// 备注信息     嵌入式 snprintf 不一定支持 %f，这里换算成 0.1 度整数再手拼，
//              输出形如 "-2.0"、"+64.0"。只在本文件 Servo Trim 页使用。
// 实现来源     自写：整数拆分 + snprintf("%d")
//-------------------------------------------------------------------------------------------------------------------
static void menu_servo_trim_text(char *buf, uint16 len, float trim)
{
    int32_t t10;
    int32_t whole;
    int32_t frac;

    t10 = (int32_t)(trim * 10.0f + ((trim >= 0.0f) ? 0.5f : -0.5f));
    whole = t10 / 10;
    frac = t10 % 10;

    if (frac < 0)
    {
        frac = -frac;
    }

    if (t10 >= 0)
    {
        snprintf(buf, len, "+%d.%d", (int)whole, (int)frac);
    }
    else
    {
        snprintf(buf, len, "-%d.%d", (int)(-whole), (int)frac);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     速度环参数格式化为两位小数
// 参数说明     buf         输出缓冲
// 参数说明     len         缓冲长度
// 参数说明     value       待显示值
// 返回参数     void
// 使用示例     menu_speed_float_text(text, sizeof(text), g_speed_param.kp);
// 备注信息     嵌入式 snprintf 不一定支持 %f，这里换算成 0.01 整数再手拼，
//              输出形如 "+0.05"、"-1.20"。只在本文件 Speed 页面使用。
// 实现来源     自写：整数拆分 + snprintf("%d")
//-------------------------------------------------------------------------------------------------------------------
static void menu_speed_float_text(char *buf, uint16 len, float value)
{
    int32_t t1000;
    int32_t whole;
    int32_t frac;

    t1000 = (int32_t)(value * 1000.0f + ((value >= 0.0f) ? 0.5f : -0.5f));
    whole = t1000 / 1000;
    frac = t1000 % 1000;

    if (frac < 0)
    {
        frac = -frac;
    }

    if (t1000 >= 0)
    {
        snprintf(buf, len, "+%d.%03d", (int)whole, (int)frac);
    }
    else
    {
        snprintf(buf, len, "-%d.%03d", (int)(-whole), (int)frac);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Servo Trim 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 WheelLeg → Trim 时由菜单框架调用
// 备注信息     清屏、标题、四路回逻辑 90 度并刷新零偏显示；
//              进入页面时四条腿会走到各自当前 trim 对应的机械零点。
// 实现来源     混合：screen_*（自写屏幕封装）+ servo_set_all/servo_get_trim（自写舵机模块）
//-------------------------------------------------------------------------------------------------------------------
static void menu_servo_trim_draw(void)
{
    balance_stop();
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Servo Trim");
    g_trim_channel = 0;
    servo_set_all(SERVO_ANGLE_CENTER, SERVO_ANGLE_CENTER,
                  SERVO_ANGLE_CENTER, SERVO_ANGLE_CENTER);
    menu_servo_trim_tick();
    screen_clear_line(14);
    screen_show_line(14, "K1/2:0.5 K3:CH K4:SAVE");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Servo Trim 页数值刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Servo Trim 页 tick 中调用
// 备注信息     第 2~3 行显示四路 trim，第 4 行显示当前通道和 90 度时的实际输出角。
//              约 100 ms 刷新一次；显示的是 RAM 中的当前值，保存前未写入 Flash。
// 实现来源     自写：servo_get_trim + menu_servo_trim_text + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_servo_trim_tick(void)
{
    char text[32];
    char t1[8];
    char t2[8];
    int out;

    menu_servo_trim_text(t1, sizeof(t1), servo_get_trim(SERVO_LF));
    menu_servo_trim_text(t2, sizeof(t2), servo_get_trim(SERVO_RF));
    snprintf(text, sizeof(text), "LF:%s RF:%s", t1, t2);
    screen_clear_line(2);
    screen_show_line(2, text);

    menu_servo_trim_text(t1, sizeof(t1), servo_get_trim(SERVO_LB));
    menu_servo_trim_text(t2, sizeof(t2), servo_get_trim(SERVO_RB));
    snprintf(text, sizeof(text), "LB:%s RB:%s", t1, t2);
    screen_clear_line(3);
    screen_show_line(3, text);

    out = (int)(SERVO_ANGLE_CENTER + servo_get_trim((servo_id_enum)g_trim_channel) + 0.5f);
    snprintf(text, sizeof(text), "CH:%s OUT:%d", servo_label[g_trim_channel], out);
    screen_clear_line(4);
    screen_show_line(4, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Servo Trim 页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     KEY1/KEY2 短按 -/+0.5 度，长按连续 -/+5 度；
//              每次修改后把当前通道重新发到逻辑 90 度，腿随之移动。
//              KEY3 切通道，KEY4 保存到 DFlash 第 1 页并返回 WheelLeg。
// 实现来源     混合：servo_set_trim/servo_set_angle/servo_trim_save（自写舵机模块）
//              + menu_go_back（自写菜单）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_servo_trim_key(uint8_t event)
{
    servo_id_enum id = (servo_id_enum)g_trim_channel;
    float trim;

    if (event & MENU_EVENT_UP)
    {
        trim = servo_get_trim(id) - 0.5f;
        servo_set_trim(id, trim);
        servo_set_angle(id, SERVO_ANGLE_CENTER);
    }

    if (event & MENU_EVENT_UP_LONG)
    {
        trim = servo_get_trim(id) - 5.0f;
        servo_set_trim(id, trim);
        servo_set_angle(id, SERVO_ANGLE_CENTER);
    }

    if (event & MENU_EVENT_DOWN)
    {
        trim = servo_get_trim(id) + 0.5f;
        servo_set_trim(id, trim);
        servo_set_angle(id, SERVO_ANGLE_CENTER);
    }

    if (event & MENU_EVENT_DOWN_LONG)
    {
        trim = servo_get_trim(id) + 5.0f;
        servo_set_trim(id, trim);
        servo_set_angle(id, SERVO_ANGLE_CENTER);
    }

    if (event & MENU_EVENT_OK)
    {
        g_trim_channel = (uint8_t)((g_trim_channel + 1) % SERVO_COUNT);
    }

    if (event & MENU_EVENT_BACK)
    {
        screen_clear_line(14);
        screen_show_line(14, "Saving...");
        servo_trim_save();
        menu_go_back();
        return 1;
    }

    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Seq Test 页整页绘制并启动四条腿依次测试
// 参数说明     void
// 返回参数     void
// 使用示例     进入 WheelLeg -> Seq Test 时由菜单框架调用
// 备注信息     清屏、标题、启动 LEG_TEST_SEQ 并显示初始状态。
//              进入页面时四路先回逻辑 90 度，然后 LF->LB->RF->RB 依次动作。
// 实现来源     混合：screen_*（自写屏幕封装）+ leg_test_start（自写测试模块）
//-------------------------------------------------------------------------------------------------------------------
static void menu_leg_seq_draw(void)
{
    balance_stop();
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Seq Test");
    leg_test_start(LEG_TEST_SEQ);
    menu_leg_test_tick();
    screen_clear_line(14);
    screen_show_line(14, "KEY4: Stop");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Pair Test 页整页绘制并启动左右两两测试
// 参数说明     void
// 返回参数     void
// 使用示例     进入 WheelLeg -> Pair Test 时由菜单框架调用
// 备注信息     清屏、标题、启动 LEG_TEST_PAIR 并显示初始状态。
//              左侧 LF+LB 先做完整套动作，停 1 s 后右侧 RF+RB 再做，最后四路一起回中。
// 实现来源     混合：screen_*（自写屏幕封装）+ leg_test_start（自写测试模块）
//-------------------------------------------------------------------------------------------------------------------
static void menu_leg_pair_draw(void)
{
    balance_stop();
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Pair Test");
    leg_test_start(LEG_TEST_PAIR);
    menu_leg_test_tick();
    screen_clear_line(14);
    screen_show_line(14, "KEY4: Stop");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     轮腿测试页状态刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Seq Test / Pair Test 页 tick 中调用
// 备注信息     第 2 行显示当前腿/侧和动作序号，第 3 行显示角度和速度，
//              第 4 行显示 RUN/WAIT/DONE；约 100 ms 刷新一次。
// 实现来源     自写：leg_test_get_status + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_leg_test_tick(void)
{
    leg_test_status_t st;
    char text[32];
    const char *state;

    leg_test_get_status(&st);

    if (st.mode == LEG_TEST_SEQ)
    {
        snprintf(text, sizeof(text), "Leg:%s Act:%d",
                 servo_label[st.leg], (int)st.action + 1);
    }
    else
    {
        snprintf(text, sizeof(text), "Side:%s Act:%d",
                 (st.leg == 0) ? "L" : "R", (int)st.action + 1);
    }
    screen_clear_line(2);
    screen_show_line(2, text);

    snprintf(text, sizeof(text), "Ang:%d Spd:%d",
             (int)(st.angle + 0.5f), (int)(st.speed + 0.5f));
    screen_clear_line(3);
    screen_show_line(3, text);

    if (st.done)
    {
        state = "DONE";
    }
    else if (st.waiting)
    {
        state = "WAIT";
    }
    else
    {
        state = "RUN";
    }

    snprintf(text, sizeof(text), "State:%s", state);
    screen_clear_line(4);
    screen_show_line(4, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     轮腿测试页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     只处理 KEY4：停止测试并返回 WheelLeg；其它按键忽略。
//              停止时舵机保持当前角度，不回中。
// 实现来源     混合：leg_test_stop（自写测试模块）+ menu_go_back（自写菜单）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_leg_test_key(uint8_t event)
{
    if (event & MENU_EVENT_BACK)
    {
        leg_test_stop();
        menu_go_back();
        return 1;
    }

    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     平衡故障码转短文本
// 参数说明     fault       故障码
// 返回参数     const char * 固定字符串，不需要释放
// 使用示例     menu_control_fault_text(st.fault)
// 备注信息     0=无,1=IMU,2=电机离线,3=未放平,4=跌倒。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static const char *menu_control_fault_text(uint8_t fault)
{
    switch (fault)
    {
        case 1:  return "IMU";
        case 2:  return "MOTOR";
        case 3:  return "LEVEL";
        case 4:  return "FALL";
        default: return "NONE";
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Control 警告文本
// 参数说明     warn        警告码，0=无，非 0=速度帧超时
// 返回参数     const char* 显示文本
// 使用示例     Status 页 Warn 行
// 备注信息     运行中速度帧超时不会停机，只在这里提示。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static const char *menu_control_warn_text(uint8_t warn)
{
    return (warn != 0) ? "MOTOR" : "NONE";
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Control 根页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 Control 时由菜单框架调用
// 备注信息     根页只显示 BalanceLoop / SpeedLoop 两个子页；
//              平衡未运行时先把四路舵机设为 LegAngle（默认 75 度）。
// 实现来源     混合：servo_set_all（自写舵机模块）+ screen_*（自写屏幕封装）
//-------------------------------------------------------------------------------------------------------------------
static void menu_control_draw(void)
{
    balance_param_t param;
    balance_status_t status;
    uint8_t i;

    balance_get_param(&param);
    balance_get_status(&status);

    if (!status.enabled)
    {
        servo_set_all(param.leg_angle, param.leg_angle,
                      param.leg_angle, param.leg_angle);
    }

    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Control");

    for (i = 0; i < 4; i++)
    {
        uint8_t line = (uint8_t)(MENU_LINE_FIRST_ITEM + i);

        if (i == current_index)
        {
            screen_show_line_highlight(line, control_items[i].name);
        }
        else
        {
            screen_clear_line(line);
            screen_show_line(line, control_items[i].name);
        }
    }

    menu_control_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Control 状态行刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Control / BalanceLoop 列表页 tick 中调用
// 备注信息     第 14 行显示 Pitch/Rate/Duty；有故障时显示故障码。
// 实现来源     自写：balance_get_status + menu_servo_trim_text + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_control_tick(void)
{
    balance_status_t st;
    char p[8];
    char r[8];
    char text[32];

    balance_get_status(&st);
    menu_servo_trim_text(p, sizeof(p), st.pitch);
    menu_servo_trim_text(r, sizeof(r), st.rate);

    if (st.fault != 0)
    {
        snprintf(text, sizeof(text), "P:%s R:%s F:%s",
                 p, r, menu_control_fault_text(st.fault));
    }
    else
    {
        snprintf(text, sizeof(text), "P:%s R:%s D:%d",
                 p, r, (int)st.duty);
    }

    screen_clear_line(14);
    screen_show_line(14, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Control 根页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     只处理 KEY4：先停速度环和平衡再返回根菜单。
// 实现来源     混合：speed_control_stop / balance_stop（自写）+ menu_go_back（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_control_key(uint8_t event)
{
    if (event & MENU_EVENT_BACK)
    {
        nav_control_stop();
        turn_control_stop();
        speed_control_stop_with_reason(SPEED_STOP_MENU);
        balance_stop();
        menu_go_back();
        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     BalanceLoop 列表页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 Control -> BalanceLoop 时调用
// 备注信息     平衡未运行时四路舵机设为 LegAngle；列表为 Start/Stop/Status/Param。
// 实现来源     混合：servo_set_all（自写舵机模块）+ screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_balance_loop_draw(void)
{
    balance_param_t param;
    balance_status_t status;
    uint8_t i;

    balance_get_param(&param);
    balance_get_status(&status);

    if (!status.enabled)
    {
        servo_set_all(param.leg_angle, param.leg_angle,
                      param.leg_angle, param.leg_angle);
    }

    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "BalanceLoop");

    for (i = 0; i < 4; i++)
    {
        uint8_t line = (uint8_t)(MENU_LINE_FIRST_ITEM + i);

        if (i == current_index)
        {
            screen_show_line_highlight(line, balance_loop_items[i].name);
        }
        else
        {
            screen_clear_line(line);
            screen_show_line(line, balance_loop_items[i].name);
        }
    }

    menu_control_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     BalanceLoop 列表页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     只处理 KEY4 返回 Control，不停平衡；UP/DOWN/OK 交给默认列表。
// 实现来源     混合：menu_go_back（自写菜单）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_balance_loop_key(uint8_t event)
{
    if (event & MENU_EVENT_BACK)
    {
        menu_go_back();
        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     BalanceLoop 按钮：启动平衡
// 参数说明     void
// 返回参数     void
// 使用示例     由 BalanceLoop 列表 Start 项调用
// 备注信息     先停腿部测试，再 balance_start；失败原因由状态行显示。
// 实现来源     混合：leg_test_stop / balance_start（自写）+ 菜单动作（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_control_start(void)
{
    leg_test_stop();
    nav_control_stop();
    turn_control_stop();
    balance_start();
    menu_control_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     BalanceLoop 按钮：停止平衡
// 参数说明     void
// 返回参数     void
// 使用示例     由 BalanceLoop 列表 Stop 项调用
// 备注信息     先停速度环再停平衡，占空比归零；舵机保持当前角度。
// 实现来源     混合：speed_control_stop / balance_stop（自写）+ 菜单动作（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_control_stop(void)
{
    nav_control_stop();
    turn_control_stop();
    speed_control_stop_with_reason(SPEED_STOP_USER);
    balance_stop();
    menu_control_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SpeedLoop 按钮：启动前进
// 参数说明     void
// 返回参数     void
// 使用示例     由 SpeedLoop 列表 Forward 项调用
// 备注信息     先启动平衡，成功后启动速度环；任一步失败都不保留速度环。
//              速度环只动腿，平衡环仍只动轮。
// 实现来源     混合：leg_test_stop / balance_start / speed_control_start（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_speed_forward(void)
{
    leg_test_stop();
    nav_control_stop();
    turn_control_stop();

    if (balance_start() != 0)
    {
        menu_speed_loop_tick();
        return;
    }

    if (speed_control_start() != 0)
    {
        balance_stop();
    }

    menu_speed_loop_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SpeedLoop 按钮：停止速度环
// 参数说明     void
// 返回参数     void
// 使用示例     由 SpeedLoop 列表 Stop 项调用
// 备注信息     停速度环并停平衡，车直接停止，不再进入直立保持。
// 实现来源     混合：speed_control_stop（自写）+ 菜单动作（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_speed_stop(void)
{
    nav_control_stop();
    turn_control_stop();
    speed_control_stop_with_reason(SPEED_STOP_USER);
    balance_stop();
    menu_speed_loop_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SpeedLoop 列表页状态行刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 SpeedLoop 列表页 tick 中调用
// 备注信息     第 14 行显示目标速度、实际速度和腿端 x。
// 实现来源     自写：speed_control_get_status + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_speed_loop_tick(void)
{
    speed_control_status_t sst;
    char t_text[8];
    char a_text[8];
    char x_text[8];
    char text[32];

    speed_control_get_status(&sst);
    menu_servo_trim_text(t_text, sizeof(t_text), sst.target * SPEED_RPM_TO_MMS / 10.0f);
    menu_servo_trim_text(a_text, sizeof(a_text), sst.actual * SPEED_RPM_TO_MMS / 10.0f);
    menu_servo_trim_text(x_text, sizeof(x_text), sst.x);

    screen_clear_line(14);
    if (sst.running)
    {
        snprintf(text, sizeof(text), "T:%s A:%s X:%s R:1", t_text, a_text, x_text);
    }
    else
    {
        snprintf(text, sizeof(text), "T:%s A:%s X:%s R:00%u", t_text, a_text, x_text,
                 (unsigned)sst.stop_reason);
    }
    screen_show_line(14, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SpeedLoop 列表页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     只处理 KEY4 返回 Control，不停速度环；UP/DOWN/OK 交给默认列表。
// 实现来源     混合：menu_go_back（自写菜单）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_speed_loop_key(uint8_t event)
{
    if (event & MENU_EVENT_BACK)
    {
        nav_control_stop();
        turn_control_stop();
        speed_control_stop_with_reason(SPEED_STOP_MENU);
        balance_stop();
        menu_go_back();
        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     转向环按钮：启动原地转向
// 参数说明     void
// 返回参数     void
// 使用示例     由 TurnLoop 列表 Start 项调用
// 备注信息     先停速度环，再启动平衡，成功后启动转向环；
//              转向环启动时会把当前车头方向清零为 yaw=0。
// 实现来源     混合：leg_test_stop / speed_control_stop / balance_start / turn_control_start（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_turn_start(void)
{
    leg_test_stop();
    nav_control_stop();
    speed_control_stop_with_reason(SPEED_STOP_MENU);

    if (balance_start() != 0)
    {
        menu_turn_loop_tick();
        return;
    }

    if (turn_control_start() != 0)
    {
        balance_stop();
    }

    menu_turn_loop_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     转向环按钮：停止
// 参数说明     void
// 返回参数     void
// 使用示例     由 TurnLoop 列表 Stop 项调用
// 备注信息     停转向、停速度环并停平衡，占空比归零，车直接停止。
// 实现来源     混合：turn_control_stop / speed_control_stop / balance_stop（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_turn_stop(void)
{
    nav_control_stop();
    turn_control_stop();
    speed_control_stop_with_reason(SPEED_STOP_USER);
    balance_stop();
    menu_turn_loop_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TurnLoop 列表页状态行刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 TurnLoop 列表页 tick 中调用
// 备注信息     第 14 行显示当前 yaw、目标 yaw、差速输出和运行标志。
// 实现来源     自写：turn_control_get_status + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_turn_loop_tick(void)
{
    turn_control_status_t tst;
    char y_text[8];
    char t_text[8];
    char text[32];
    int turn_i;

    turn_control_get_status(&tst);
    menu_servo_trim_text(y_text, sizeof(y_text), tst.yaw);
    menu_servo_trim_text(t_text, sizeof(t_text), tst.target_yaw);
    turn_i = (int)((tst.turn >= 0.0f) ? (tst.turn + 0.5f) : (tst.turn - 0.5f));

    screen_clear_line(14);
    snprintf(text, sizeof(text), "Y:%s T:%s U:%d R:%u",
             y_text, t_text, turn_i, (unsigned)tst.running);
    screen_show_line(14, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TurnLoop 列表页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     KEY4 返回 Control 前停转向、停速度环和平衡；UP/DOWN/OK 交给默认列表。
// 实现来源     混合：turn_control_stop / speed_control_stop / balance_stop（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_turn_loop_key(uint8_t event)
{
    if (event & MENU_EVENT_BACK)
    {
        nav_control_stop();
        turn_control_stop();
        speed_control_stop_with_reason(SPEED_STOP_MENU);
        balance_stop();
        menu_go_back();
        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Turn Status 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 TurnLoop -> Status 时调用
// 备注信息     清屏、标题并立即刷新状态。
// 实现来源     自写：screen_* + menu_turn_status_tick
//-------------------------------------------------------------------------------------------------------------------
static void menu_turn_status_draw(void)
{
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Turn Status");
    screen_show_line(14, "KEY4: Back");
    menu_turn_status_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Turn Status 页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Turn Status 页 tick 中调用
// 备注信息     显示 State/Yaw/Target/Error/RateT/Rate/RateE/Turn/IntY/IntR，约 100ms 刷新。
// 实现来源     自写：turn_control_get_status + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_turn_status_tick(void)
{
    turn_control_status_t tst;
    char t[8];
    char text[32];
    int turn_i;

    turn_control_get_status(&tst);

    screen_clear_line(2);
    screen_show_line(2, tst.running ? "State : RUN" : "State : STOP");

    menu_servo_trim_text(t, sizeof(t), tst.yaw);
    snprintf(text, sizeof(text), "Yaw   : %s deg", t);
    screen_clear_line(3);
    screen_show_line(3, text);

    menu_servo_trim_text(t, sizeof(t), tst.target_yaw);
    snprintf(text, sizeof(text), "Target: %s deg", t);
    screen_clear_line(4);
    screen_show_line(4, text);

    menu_servo_trim_text(t, sizeof(t), tst.error);
    snprintf(text, sizeof(text), "Error : %s deg", t);
    screen_clear_line(5);
    screen_show_line(5, text);

    menu_servo_trim_text(t, sizeof(t), tst.rate_target);
    snprintf(text, sizeof(text), "RateT : %s dps", t);
    screen_clear_line(6);
    screen_show_line(6, text);

    menu_servo_trim_text(t, sizeof(t), tst.yaw_rate);
    snprintf(text, sizeof(text), "Rate  : %s dps", t);
    screen_clear_line(7);
    screen_show_line(7, text);

    menu_servo_trim_text(t, sizeof(t), tst.rate_error);
    snprintf(text, sizeof(text), "RateE : %s dps", t);
    screen_clear_line(8);
    screen_show_line(8, text);

    turn_i = (int)((tst.turn >= 0.0f) ? (tst.turn + 0.5f) : (tst.turn - 0.5f));
    snprintf(text, sizeof(text), "Turn  : %d", turn_i);
    screen_clear_line(9);
    screen_show_line(9, text);

    menu_servo_trim_text(t, sizeof(t), tst.integral_yaw);
    snprintf(text, sizeof(text), "IntY  : %s", t);
    screen_clear_line(10);
    screen_show_line(10, text);

    menu_servo_trim_text(t, sizeof(t), tst.integral_rate);
    snprintf(text, sizeof(text), "IntR  : %s", t);
    screen_clear_line(11);
    screen_show_line(11, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Turn Param 页单行显示
// 参数说明     index       字段序号
// 参数说明     line        屏幕行号
// 参数说明     text        显示文本
// 返回参数     void
// 使用示例     内部使用
// 备注信息     当前选中字段反色，其余字段清行后显示。
// 实现来源     自写：screen_show_line_highlight / screen_clear_line / screen_show_line
//-------------------------------------------------------------------------------------------------------------------
static void menu_turn_param_line(uint8_t index, uint8_t line, const char *text)
{
    if (index == g_turn_param_index)
    {
        screen_show_line_highlight(line, text);
    }
    else
    {
        screen_clear_line(line);
        screen_show_line(line, text);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Turn Param 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 TurnLoop -> Param 时调用
// 备注信息     从 turn_control 模块加载参数，选中第 0 项并刷新。
// 实现来源     混合：turn_control_get_param（自写转向环模块）+ screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_turn_param_draw(void)
{
    turn_control_get_param(&g_turn_param);
    g_turn_param_index = 0;

    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Turn Param");
    menu_turn_param_tick();

    screen_clear_line(14);
    screen_show_line(14, "K1/2:+- K3:Next K4:Save&Back");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Turn Param 页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     每次按键后或 tick 调用
// 备注信息     显示 Target/KpY/KiY/KdY/KpR/KiR/KdR/RateMax/TurnMax/Dir 十项。
// 实现来源     自写：snprintf + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_turn_param_tick(void)
{
    char t[8];
    char text[32];

    menu_servo_trim_text(t, sizeof(t), g_turn_param.target_yaw);
    snprintf(text, sizeof(text), "Target: %s deg", t);
    menu_turn_param_line(0, 2, text);

    menu_speed_float_text(t, sizeof(t), g_turn_param.kp_yaw);
    snprintf(text, sizeof(text), "KpY   : %s", t);
    menu_turn_param_line(1, 3, text);

    menu_speed_float_text(t, sizeof(t), g_turn_param.ki_yaw);
    snprintf(text, sizeof(text), "KiY   : %s", t);
    menu_turn_param_line(2, 4, text);

    menu_speed_float_text(t, sizeof(t), g_turn_param.kd_yaw);
    snprintf(text, sizeof(text), "KdY   : %s", t);
    menu_turn_param_line(3, 5, text);

    menu_speed_float_text(t, sizeof(t), g_turn_param.kp_rate);
    snprintf(text, sizeof(text), "KpR   : %s", t);
    menu_turn_param_line(4, 6, text);

    menu_speed_float_text(t, sizeof(t), g_turn_param.ki_rate);
    snprintf(text, sizeof(text), "KiR   : %s", t);
    menu_turn_param_line(5, 7, text);

    menu_speed_float_text(t, sizeof(t), g_turn_param.kd_rate);
    snprintf(text, sizeof(text), "KdR   : %s", t);
    menu_turn_param_line(6, 8, text);

    snprintf(text, sizeof(text), "RateMax: %d", (int)(g_turn_param.yaw_rate_max + 0.5f));
    menu_turn_param_line(7, 9, text);

    snprintf(text, sizeof(text), "TurnMax: %d", (int)(g_turn_param.turn_max + 0.5f));
    menu_turn_param_line(8, 10, text);

    snprintf(text, sizeof(text), "Dir   : %+d", (int)g_turn_param.dir);
    menu_turn_param_line(9, 11, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Turn Param 页步进调整
// 参数说明     dir          +1=增加，-1=减少
// 参数说明     long_step    0=短按步长，1=长按步长
// 返回参数     void
// 使用示例     menu_turn_param_step(1, 0);
// 备注信息     按当前字段选择步长，修改后交给 turn_control_set_param 限幅。
// 实现来源     混合：turn_control_set_param / turn_control_get_param（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_turn_param_step(int8_t dir, uint8_t long_step)
{
    float step;

    switch (g_turn_param_index)
    {
        case 0:
            step = long_step ? 10.0f : 1.0f;
            g_turn_param.target_yaw += (float)dir * step;
            break;
        case 1:
            step = long_step ? 5.0f : 0.5f;
            g_turn_param.kp_yaw += (float)dir * step;
            break;
        case 2:
            step = long_step ? 0.1f : 0.01f;
            g_turn_param.ki_yaw += (float)dir * step;
            break;
        case 3:
            step = long_step ? 1.0f : 0.1f;
            g_turn_param.kd_yaw += (float)dir * step;
            break;
        case 4:
            step = long_step ? 1.0f : 0.1f;
            g_turn_param.kp_rate += (float)dir * step;
            break;
        case 5:
            step = long_step ? 0.1f : 0.01f;
            g_turn_param.ki_rate += (float)dir * step;
            break;
        case 6:
            step = long_step ? 1.0f : 0.1f;
            g_turn_param.kd_rate += (float)dir * step;
            break;
        case 7:
            step = long_step ? 50.0f : 10.0f;
            g_turn_param.yaw_rate_max += (float)dir * step;
            break;
        case 8:
            step = long_step ? 200.0f : 50.0f;
            g_turn_param.turn_max += (float)dir * step;
            break;
        case 9:
        default:
            if (!long_step)
            {
                g_turn_param.dir = (int8_t)(-g_turn_param.dir);
            }
            break;
    }

    turn_control_set_param(&g_turn_param);
    turn_control_get_param(&g_turn_param);
    menu_turn_param_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Turn Param 页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     KEY1 增加、KEY2 减少，KEY3 切字段，KEY4 停控制并保存到 DFlash page 5 后返回。
// 实现来源     混合：turn_control_set_param / turn_control_save（自写）+ 菜单（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_turn_param_key(uint8_t event)
{
    if (event & MENU_EVENT_UP)
    {
        menu_turn_param_step(1, 0);
    }

    if (event & MENU_EVENT_UP_LONG)
    {
        menu_turn_param_step(1, 1);
    }

    if (event & MENU_EVENT_DOWN)
    {
        menu_turn_param_step(-1, 0);
    }

    if (event & MENU_EVENT_DOWN_LONG)
    {
        menu_turn_param_step(-1, 1);
    }

    if (event & MENU_EVENT_OK)
    {
        g_turn_param_index = (uint8_t)((g_turn_param_index + 1) % 10);
        menu_turn_param_tick();
    }

    if (event & MENU_EVENT_BACK)
    {
        screen_clear_line(14);
        screen_show_line(14, "Saving...");
        nav_control_stop();
        turn_control_stop();
        nav_control_stop();
        speed_control_stop_with_reason(SPEED_STOP_SAVE);
        balance_stop();
        turn_control_set_param(&g_turn_param);
        if (turn_control_save() != 0)
        {
            screen_clear_line(14);
            screen_show_line(14, "SAVE FAIL");
            return 1;
        }
        menu_go_back();
        return 1;
    }

    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Driving 按钮：启动整车行驶
// 参数说明     void
// 返回参数     void
// 使用示例     由 Driving 列表 Start 项调用
// 备注信息     依次启动平衡、速度环、转向环、清零起点位置并启动目标点导航；
//              转向启动时清除 yaw，INS 位置清零；任一步失败都回滚已启动的环；
//              速度目标沿用 Speed Param 巡航速度，目标点来自 Drive Target 保存值。
// 实现来源     混合：balance_start / speed_control_start / turn_control_start / ins_reset / nav_control_start（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_start(void)
{
    leg_test_stop();
    nav_control_stop();
    turn_control_stop();
    speed_control_stop_with_reason(SPEED_STOP_MENU);

    if (balance_start() != 0)
    {
        menu_driving_tick();
        return;
    }

    if (speed_control_start() != 0)
    {
        balance_stop();
        menu_driving_tick();
        return;
    }

    if (turn_control_start() != 0)
    {
        speed_control_stop_with_reason(SPEED_STOP_START_FAIL);
        balance_stop();
    }
    else
    {
        ins_reset();                /* 起点位置清零，yaw 已在 turn_control_start 内清零 */
        if (nav_control_start() != 0)
        {
            nav_control_stop();
            turn_control_stop();
            speed_control_stop_with_reason(SPEED_STOP_START_FAIL);
            balance_stop();
        }
    }

    menu_driving_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Driving 按钮：停止整车行驶
// 参数说明     void
// 返回参数     void
// 使用示例     由 Driving 列表 Stop 项调用
// 备注信息     三环一起停：停转向、停速度环、停平衡，占空比归零。
// 实现来源     混合：turn_control_stop / speed_control_stop / balance_stop（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_stop(void)
{
    nav_control_stop();
    turn_control_stop();
    speed_control_stop_with_reason(SPEED_STOP_USER);
    balance_stop();
    menu_driving_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Driving 列表页状态行刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Driving 列表页 tick 中调用
// 备注信息     第 14 行显示到目标距离（cm）、目标航向和当前 yaw。
// 实现来源     自写：nav_control_get_status + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_tick(void)
{
    nav_control_status_t nst;
    char y_text[8];
    char text[32];
    int dist_cm;

    nav_control_get_status(&nst);
    menu_servo_trim_text(y_text, sizeof(y_text), nst.yaw);
    dist_cm = (int)(nst.distance / 10.0f + 0.5f);

    screen_clear_line(14);
    snprintf(text, sizeof(text), "P:%u/%u D:%d Y:%s",
             (unsigned)(nst.point_index + 1), (unsigned)nst.point_count,
             dist_cm, y_text);
    screen_show_line(14, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Driving 列表页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     KEY4 返回 Control 前停三环；UP/DOWN/OK 交给默认列表导航。
// 实现来源     混合：turn_control_stop / speed_control_stop / balance_stop（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_driving_key(uint8_t event)
{
    if (event & MENU_EVENT_BACK)
    {
        nav_control_stop();
        turn_control_stop();
        speed_control_stop_with_reason(SPEED_STOP_MENU);
        balance_stop();
        menu_go_back();
        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Driving Status 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 Driving -> Status 时调用
// 备注信息     清屏、标题并立即刷新状态。
// 实现来源     自写：screen_* + menu_driving_status_tick
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_status_draw(void)
{
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Drive Status");
    screen_show_line(14, "KEY4: Back");
    menu_driving_status_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Driving Status 页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Driving Status 页 tick 中调用
// 备注信息     显示导航 State/X/Y/Target/Dist/Hdg/Yaw/Spd/Turn/Pitch/Duty，约 100ms 刷新。
// 实现来源     自写：balance_get_status / speed_control_get_status / turn_control_get_status + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_status_tick(void)
{
    balance_status_t bst;
    speed_control_status_t sst;
    turn_control_status_t tst;
    nav_control_status_t nst;
    char a[8];
    char b[8];
    char text[32];
    int turn_i;

    balance_get_status(&bst);
    speed_control_get_status(&sst);
    turn_control_get_status(&tst);
    nav_control_get_status(&nst);

    screen_clear_line(2);
    if (nst.state == NAV_STATE_RUN)
    {
        snprintf(text, sizeof(text), "State : RUN %u/%u",
                 (unsigned)(nst.point_index + 1), (unsigned)nst.point_count);
        screen_show_line(2, text);
    }
    else if (nst.state == NAV_STATE_ARRIVED)
    {
        snprintf(text, sizeof(text), "State : ARRIVED %u/%u",
                 (unsigned)(nst.point_index + 1), (unsigned)nst.point_count);
        screen_show_line(2, text);
    }
    else
    {
        screen_show_line(2, "State : STOP");
    }

    menu_servo_trim_text(a, sizeof(a), nst.x / 10.0f);
    snprintf(text, sizeof(text), "X   : %s cm", a);
    screen_clear_line(3);
    screen_show_line(3, text);

    menu_servo_trim_text(a, sizeof(a), nst.y / 10.0f);
    snprintf(text, sizeof(text), "Y   : %s cm", a);
    screen_clear_line(4);
    screen_show_line(4, text);

    menu_servo_trim_text(a, sizeof(a), nst.target_x / 10.0f);
    snprintf(text, sizeof(text), "TgtX: %s cm", a);
    screen_clear_line(5);
    screen_show_line(5, text);

    menu_servo_trim_text(a, sizeof(a), nst.target_y / 10.0f);
    snprintf(text, sizeof(text), "TgtY: %s cm", a);
    screen_clear_line(6);
    screen_show_line(6, text);

    menu_servo_trim_text(a, sizeof(a), nst.distance / 10.0f);
    snprintf(text, sizeof(text), "Dist: %s cm", a);
    screen_clear_line(7);
    screen_show_line(7, text);

    menu_servo_trim_text(a, sizeof(a), nst.target_heading);
    snprintf(text, sizeof(text), "Hdg : %s deg", a);
    screen_clear_line(8);
    screen_show_line(8, text);

    menu_servo_trim_text(a, sizeof(a), nst.yaw);
    snprintf(text, sizeof(text), "Yaw : %s deg", a);
    screen_clear_line(9);
    screen_show_line(9, text);

    menu_servo_trim_text(a, sizeof(a), sst.target * SPEED_RPM_TO_MMS / 10.0f);
    menu_servo_trim_text(b, sizeof(b), sst.actual * SPEED_RPM_TO_MMS / 10.0f);
    snprintf(text, sizeof(text), "Spd : %s / %s", a, b);
    screen_clear_line(10);
    screen_show_line(10, text);

    turn_i = (int)((tst.turn >= 0.0f) ? (tst.turn + 0.5f) : (tst.turn - 0.5f));
    snprintf(text, sizeof(text), "Turn: %d", turn_i);
    screen_clear_line(11);
    screen_show_line(11, text);

    menu_servo_trim_text(a, sizeof(a), bst.pitch);
    menu_servo_trim_text(b, sizeof(b), bst.rate);
    snprintf(text, sizeof(text), "Pit : %s / %s", a, b);
    screen_clear_line(12);
    screen_show_line(12, text);

    snprintf(text, sizeof(text), "Duty: %d", (int)bst.duty);
    screen_clear_line(13);
    screen_show_line(13, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Target 列表/编辑共用的单行显示
// 参数说明     index       字段序号
// 参数说明     line        屏幕行号
// 参数说明     text        显示文本
// 返回参数     void
// 使用示例     内部使用
// 备注信息     当前选中字段反色，其余字段清行后显示。
// 实现来源     自写：screen_show_line_highlight / screen_clear_line / screen_show_line
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_target_line(uint8_t index, uint8_t line, const char *text)
{
    if (index == g_target_field)
    {
        screen_show_line_highlight(line, text);
    }
    else
    {
        screen_clear_line(line);
        screen_show_line(line, text);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Target 目标点列表刷新
// 参数说明     void
// 返回参数     void
// 使用示例     进入 Target 列表或增删/切换选择时调用
// 备注信息     显示 Point1~PointN，当前选中项反色；底部提示按键。
//              每个点显示坐标和到达半径（cm，内部 mm）。
// 实现来源     混合：nav_control_get_count / nav_control_get_point（自写）+ screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_target_list_show(void)
{
    uint8_t count = nav_control_get_count();
    uint8_t i;
    nav_point_t p;
    char x[8];
    char y[8];
    char r[8];
    char text[32];

    if (current_index >= count)
    {
        current_index = (uint8_t)(count - 1);
    }

    for (i = 0; i < NAV_MAX_POINTS; i++)
    {
        screen_clear_line((uint8_t)(2 + i));
    }

    for (i = 0; i < count; i++)
    {
        if (nav_control_get_point(i, &p) != 0)
        {
            break;
        }

        menu_servo_trim_text(x, sizeof(x), p.target_x / 10.0f);
        menu_servo_trim_text(y, sizeof(y), p.target_y / 10.0f);
        menu_servo_trim_text(r, sizeof(r), p.arrive_r / 10.0f);
        snprintf(text, sizeof(text), "Point%u %s,%s R:%s",
                 (unsigned)(i + 1), x, y, r);

        if (i == current_index)
        {
            screen_show_line_highlight((uint8_t)(2 + i), text);
        }
        else
        {
            screen_show_line((uint8_t)(2 + i), text);
        }
    }

    screen_clear_line(12);
    screen_clear_line(13);
    screen_show_line(13, "K3L:Add  K4:Save");
    screen_clear_line(14);
    screen_show_line(14, "K1/2:Select K3:Edit");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Point 编辑页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     进入 Point 编辑或步进调整后调用
// 备注信息     显示 TargetX/TargetY/ArriveR/Delete 四项，当前项反色；
//              Delete 项按 KEY3 删除该点。
// 实现来源     自写：snprintf + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_target_edit_tick(void)
{
    char t[8];
    char text[32];

    menu_servo_trim_text(t, sizeof(t), g_target_point.target_x / 10.0f);
    snprintf(text, sizeof(text), "TargetX: %s cm", t);
    menu_driving_target_line(0, 2, text);

    menu_servo_trim_text(t, sizeof(t), g_target_point.target_y / 10.0f);
    snprintf(text, sizeof(text), "TargetY: %s cm", t);
    menu_driving_target_line(1, 3, text);

    menu_servo_trim_text(t, sizeof(t), g_target_point.arrive_r / 10.0f);
    snprintf(text, sizeof(text), "ArriveR: %s cm", t);
    menu_driving_target_line(2, 4, text);

    menu_driving_target_line(3, 5, "Delete");

    screen_clear_line(12);
    screen_clear_line(13);
    screen_clear_line(14);
    if (g_target_field == 3)
    {
        screen_show_line(14, "K3:Delete K4:Back");
    }
    else
    {
        screen_show_line(14, "K1/2:+- K3:Next K4:Back");
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     进入当前选中目标点的编辑页
// 参数说明     void
// 返回参数     void
// 使用示例     Target 列表按 KEY3 时调用
// 备注信息     读取当前点参数，切换编辑模式并刷新屏幕。
// 实现来源     混合：nav_control_get_point（自写）+ screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_target_enter_edit(void)
{
    char text[32];

    if (nav_control_get_point(current_index, &g_target_point) != 0)
    {
        return;
    }

    g_target_edit_index = current_index;
    g_target_mode = 1;
    g_target_field = 0;

    screen_clear();
    snprintf(text, sizeof(text), "Edit Point%u", (unsigned)(g_target_edit_index + 1));
    screen_show_line_highlight(MENU_LINE_TITLE, text);
    menu_driving_target_edit_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     退出目标点编辑页，返回 Target 列表
// 参数说明     void
// 返回参数     void
// 使用示例     Point 编辑页按 KEY4 时调用
// 备注信息     回到列表并保持选中刚才编辑的点。
// 实现来源     自写：screen_* + menu_driving_target_list_show
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_target_exit_edit(void)
{
    g_target_mode = 0;
    current_index = g_target_edit_index;

    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Target");
    menu_driving_target_list_show();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Target 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 Driving -> Target 时调用
// 备注信息     先停控制，加载目标点列表并选中第 0 项。
// 实现来源     混合：nav_control_stop / turn_control_stop / speed_control_stop /
//              balance_stop + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_target_draw(void)
{
    nav_control_stop();
    turn_control_stop();
    speed_control_stop_with_reason(SPEED_STOP_MENU);
    balance_stop();

    g_target_mode = 0;
    g_target_field = 0;
    if (current_index >= nav_control_get_count())
    {
        current_index = 0;
    }

    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Target");
    menu_driving_target_list_show();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Target 页周期刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Target 编辑页 tick 中刷新数值
// 备注信息     列表模式不需要周期刷新；编辑模式刷新当前点数值和提示。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_target_tick(void)
{
    if (g_target_mode == 1)
    {
        menu_driving_target_edit_tick();
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Point 编辑页步进调整
// 参数说明     dir          +1=增加，-1=减少
// 参数说明     long_step    0=短按步长，1=长按步长
// 返回参数     void
// 使用示例     menu_driving_target_step(1, 0);
// 备注信息     TargetX/Y 短按 10cm、长按 50cm；ArriveR 短按 5cm、长按 20cm；
//              Delete 行不调整数值。
// 实现来源     混合：nav_control_set_point / nav_control_get_point（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_driving_target_step(int8_t dir, uint8_t long_step)
{
    float step;

    switch (g_target_field)
    {
        case 0:
            step = long_step ? 500.0f : 100.0f;
            g_target_point.target_x += (float)dir * step;
            break;
        case 1:
            step = long_step ? 500.0f : 100.0f;
            g_target_point.target_y += (float)dir * step;
            break;
        case 2:
            step = long_step ? 200.0f : 50.0f;
            g_target_point.arrive_r += (float)dir * step;
            break;
        case 3:
        default:
            return;
    }

    if (nav_control_set_point(g_target_edit_index, &g_target_point) == 0)
    {
        nav_control_get_point(g_target_edit_index, &g_target_point);
    }
    menu_driving_target_edit_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Target 页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     列表：KEY1/2 上下移动，KEY3 进入编辑，长按 KEY3 在末尾新增点，
//              KEY4 保存列表到 DFlash page 6 并返回 Driving；
//              编辑：KEY1/2 调整当前参数，KEY3 下移字段，Delete 行按 KEY3 删除，
//              KEY4 返回列表。
// 实现来源     混合：nav_control_add_point / nav_control_delete_point /
//              nav_control_set_point / nav_control_save（自写）+ 菜单（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_driving_target_key(uint8_t event)
{
    if (g_target_mode == 0)
    {
        uint8_t count = nav_control_get_count();

        if (event & MENU_EVENT_UP)
        {
            current_index = (current_index == 0) ? (uint8_t)(count - 1)
                                                 : (uint8_t)(current_index - 1);
            menu_driving_target_list_show();
        }
        else if (event & MENU_EVENT_DOWN)
        {
            current_index = (uint8_t)((current_index + 1 >= count) ? 0 : (current_index + 1));
            menu_driving_target_list_show();
        }
        else if (event & MENU_EVENT_OK_LONG)
        {
            nav_point_t p;
            p.target_x = 0.0f;
            p.target_y = 0.0f;
            p.arrive_r = NAV_ARRIVE_R_DEFAULT;

            if (nav_control_add_point(&p) == 0)
            {
                current_index = (uint8_t)(nav_control_get_count() - 1);
                menu_driving_target_list_show();
            }
            else
            {
                screen_clear_line(12);
                screen_show_line(12, "MAX POINTS");
            }
        }
        else if (event & MENU_EVENT_OK)
        {
            menu_driving_target_enter_edit();
        }
        else if (event & MENU_EVENT_BACK)
        {
            screen_clear_line(13);
            screen_show_line(13, "Saving...");
            nav_control_stop();
            turn_control_stop();
            speed_control_stop_with_reason(SPEED_STOP_SAVE);
            balance_stop();
            if (nav_control_save() != 0)
            {
                screen_clear_line(13);
                screen_show_line(13, "SAVE FAIL");
                return 1;
            }
            menu_go_back();
            return 1;
        }

        return 1;
    }

    /* Point 编辑模式 */
    if (event & MENU_EVENT_UP)
    {
        menu_driving_target_step(1, 0);
    }

    if (event & MENU_EVENT_UP_LONG)
    {
        menu_driving_target_step(1, 1);
    }

    if (event & MENU_EVENT_DOWN)
    {
        menu_driving_target_step(-1, 0);
    }

    if (event & MENU_EVENT_DOWN_LONG)
    {
        menu_driving_target_step(-1, 1);
    }

    if (event & MENU_EVENT_OK)
    {
        if (g_target_field < 3)
        {
            g_target_field++;
            menu_driving_target_edit_tick();
        }
        else
        {
            if (nav_control_delete_point(g_target_edit_index) == 0)
            {
                if (current_index >= nav_control_get_count())
                {
                    current_index = (uint8_t)(nav_control_get_count() - 1);
                }
                menu_driving_target_exit_edit();
            }
            else
            {
                screen_clear_line(12);
                screen_show_line(12, "KEEP AT LEAST 1");
            }
        }
    }

    if (event & MENU_EVENT_BACK)
    {
        menu_driving_target_exit_edit();
        return 1;
    }

    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     INS 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入主菜单 INS 页时调用
// 备注信息     清屏、画标题和底部提示，并立即刷新一次位置。
//              进入后位置积分一直在主循环运行，可手推车观察 X/Y。
// 实现来源     自写：screen_* + menu_ins_tick
//-------------------------------------------------------------------------------------------------------------------
static void menu_ins_draw(void)
{
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "INS");
    screen_show_line(14, "K3:Reset Pos&Yaw");
    menu_ins_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     INS 页数值刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 INS 页 tick 中调用
// 备注信息     显示 X/Y（cm）、前进速度（cm/s）、yaw（deg）及 IMU/电机在线状态，
//              约 100ms 刷新。
// 实现来源     自写：ins_get_data / imu_get_data / motor_get_data + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_ins_tick(void)
{
    ins_data_t ins;
    imu_data_t imu;
    motor_data_t motor;
    char a[8];
    char text[32];

    ins_get_data(&ins);
    imu_get_data(&imu);
    motor_get_data(&motor);

    menu_servo_trim_text(a, sizeof(a), ins.x / 10.0f);
    snprintf(text, sizeof(text), "X   : %s cm", a);
    screen_clear_line(2);
    screen_show_line(2, text);

    menu_servo_trim_text(a, sizeof(a), ins.y / 10.0f);
    snprintf(text, sizeof(text), "Y   : %s cm", a);
    screen_clear_line(3);
    screen_show_line(3, text);

    menu_servo_trim_text(a, sizeof(a), ins.speed / 10.0f);
    snprintf(text, sizeof(text), "Spd : %s cm/s", a);
    screen_clear_line(4);
    screen_show_line(4, text);

    menu_servo_trim_text(a, sizeof(a), ins.yaw);
    snprintf(text, sizeof(text), "Yaw : %s deg", a);
    screen_clear_line(5);
    screen_show_line(5, text);

    snprintf(text, sizeof(text), "IMU : %s", imu.ready ? "OK" : "--");
    screen_clear_line(6);
    screen_show_line(6, text);

    snprintf(text, sizeof(text), "Motor: %s", motor.online ? "ON" : "--");
    screen_clear_line(7);
    screen_show_line(7, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     INS 页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     短按 KEY3 同时清零位置和 yaw，方便重新手推测试；KEY4 由默认处理返回。
// 实现来源     混合：imu_yaw_zero / ins_reset（自写）+ 菜单按键处理（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_ins_key(uint8_t event)
{
    if (event & MENU_EVENT_OK)
    {
        imu_yaw_zero();
        ins_reset();
        menu_ins_tick();
        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Control Status 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 BalanceLoop -> Status 时调用
// 备注信息     清屏、标题并立即刷新状态。
// 实现来源     自写：screen_* + menu_control_status_tick
//-------------------------------------------------------------------------------------------------------------------
static void menu_control_status_draw(void)
{
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Balance Status");
    menu_control_status_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Control Status 页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Control Status 页 tick 中调用
// 备注信息     显示 State/Pitch/Rate/Duty/Target/Leg/Fault/Save/Warn，约 100ms 刷新。
// 实现来源     自写：balance_get_status / balance_get_param + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_control_status_tick(void)
{
    balance_status_t st;
    balance_param_t param;
    char pitch[8];
    char rate[8];
    char target[8];
    char text[32];

    balance_get_status(&st);
    balance_get_param(&param);
    menu_servo_trim_text(pitch, sizeof(pitch), st.pitch);
    menu_servo_trim_text(rate, sizeof(rate), st.rate);
    menu_servo_trim_text(target, sizeof(target), param.target);

    screen_clear_line(2);
    snprintf(text, sizeof(text), "State : %s", st.enabled ? "ON" : "OFF");
    screen_show_line(2, text);

    screen_clear_line(3);
    snprintf(text, sizeof(text), "Pitch : %s", pitch);
    screen_show_line(3, text);

    screen_clear_line(4);
    snprintf(text, sizeof(text), "Rate  : %s", rate);
    screen_show_line(4, text);

    screen_clear_line(5);
    snprintf(text, sizeof(text), "Duty  : %d", (int)st.duty);
    screen_show_line(5, text);

    screen_clear_line(6);
    snprintf(text, sizeof(text), "Target: %s", target);
    screen_show_line(6, text);

    screen_clear_line(7);
    snprintf(text, sizeof(text), "Leg   : %d", (int)(param.leg_angle + 0.5f));
    screen_show_line(7, text);

    screen_clear_line(8);
    snprintf(text, sizeof(text), "Fault : %s", menu_control_fault_text(st.fault));
    screen_show_line(8, text);

    screen_clear_line(9);
    snprintf(text, sizeof(text), "Save  : %s", st.loaded ? "LOAD" : "DEF");
    screen_show_line(9, text);

    screen_clear_line(10);
    snprintf(text, sizeof(text), "Warn  : %s", menu_control_warn_text(st.warn));
    screen_show_line(10, text);

    screen_clear_line(14);
    screen_show_line(14, "KEY4: Back");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Speed Status 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 SpeedLoop -> Status 时调用
// 备注信息     清屏、标题并立即刷新状态。
// 实现来源     自写：screen_* + menu_speed_status_tick
//-------------------------------------------------------------------------------------------------------------------
static void menu_speed_status_draw(void)
{
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Speed Status");
    menu_speed_status_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Speed Status 页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Speed Status 页 tick 中调用
// 备注信息     显示 State/SpdT/SpdA/Out/LegX，约 100ms 刷新。
// 实现来源     自写：speed_control_get_status + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_speed_status_tick(void)
{
    speed_control_status_t sst;
    char t_text[8];
    char a_text[8];
    char out_text[8];
    char x_text[8];
    char text[32];

    speed_control_get_status(&sst);
    menu_servo_trim_text(t_text, sizeof(t_text), sst.target * SPEED_RPM_TO_MMS / 10.0f);
    menu_servo_trim_text(a_text, sizeof(a_text), sst.actual * SPEED_RPM_TO_MMS / 10.0f);
    menu_speed_float_text(out_text, sizeof(out_text), sst.out);
    menu_speed_float_text(x_text, sizeof(x_text), sst.x);

    screen_clear_line(2);
    snprintf(text, sizeof(text), "State : %s", sst.enabled ? "ON" : "OFF");
    screen_show_line(2, text);

    screen_clear_line(3);
    snprintf(text, sizeof(text), "SpdT  : %s cm/s", t_text);
    screen_show_line(3, text);

    screen_clear_line(4);
    snprintf(text, sizeof(text), "SpdA  : %s cm/s", a_text);
    screen_show_line(4, text);

    screen_clear_line(5);
    snprintf(text, sizeof(text), "Out   : %s mm", out_text);
    screen_show_line(5, text);

    screen_clear_line(6);
    snprintf(text, sizeof(text), "LegX  : %s mm", x_text);
    screen_show_line(6, text);

    screen_clear_line(14);
    screen_show_line(14, "KEY4: Back");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Balance Param 页单行显示
// 参数说明     index       字段序号
// 参数说明     line        屏幕行号
// 参数说明     text        显示文本
// 返回参数     void
// 使用示例     内部使用
// 备注信息     当前选中字段反色，其余字段清行后显示。
// 实现来源     自写：screen_show_line_highlight / screen_clear_line / screen_show_line
//-------------------------------------------------------------------------------------------------------------------
static void menu_control_param_line(uint8_t index, uint8_t line, const char *text)
{
    if (index == g_control_param_index)
    {
        screen_show_line_highlight(line, text);
    }
    else
    {
        screen_clear_line(line);
        screen_show_line(line, text);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Balance Param 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 BalanceLoop -> Param 时调用
// 备注信息     从 balance 模块加载当前参数，选中第 0 项并刷新。
// 实现来源     混合：balance_get_param（自写平衡模块）+ screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_control_param_draw(void)
{
    balance_get_param(&g_control_param);
    g_control_param_index = 0;

    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Balance Param");
    menu_control_param_tick();

    screen_clear_line(14);
    screen_show_line(14, "K1/2:+- K3:Next K4:Save&Back");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Balance Param 页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     每次按键后或 tick 调用
// 备注信息     显示 Target/Kp/Kd/Ki/LegAngle/DutyMax/Dir 七项。
// 实现来源     自写：menu_servo_trim_text + snprintf + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_control_param_tick(void)
{
    char t[8];
    char text[32];

    menu_servo_trim_text(t, sizeof(t), g_control_param.target);
    snprintf(text, sizeof(text), "Target: %s", t);
    menu_control_param_line(0, 2, text);

    menu_servo_trim_text(t, sizeof(t), g_control_param.kp);
    snprintf(text, sizeof(text), "Kp    : %s", t);
    menu_control_param_line(1, 3, text);

    menu_servo_trim_text(t, sizeof(t), g_control_param.kd);
    snprintf(text, sizeof(text), "Kd    : %s", t);
    menu_control_param_line(2, 4, text);

    menu_servo_trim_text(t, sizeof(t), g_control_param.ki);
    snprintf(text, sizeof(text), "Ki    : %s", t);
    menu_control_param_line(3, 5, text);

    snprintf(text, sizeof(text), "Leg   : %d", (int)(g_control_param.leg_angle + 0.5f));
    menu_control_param_line(4, 6, text);

    snprintf(text, sizeof(text), "Dmax  : %d", (int)g_control_param.duty_max);
    menu_control_param_line(5, 7, text);

    snprintf(text, sizeof(text), "Dir   : %+d", (int)g_control_param.dir);
    menu_control_param_line(6, 8, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Balance Param 页步进调整
// 参数说明     dir          +1=增加，-1=减少
// 参数说明     long_step    0=短按步长，1=长按步长
// 返回参数     void
// 使用示例     menu_control_param_step(1, 0);
// 备注信息     按当前字段选择步长，修改后交给 balance_set_param 限幅，
//              再读回显示；LegAngle 不会立即动舵机。
// 实现来源     混合：balance_set_param / balance_get_param（自写平衡模块）
//-------------------------------------------------------------------------------------------------------------------
static void menu_control_param_step(int8_t dir, uint8_t long_step)
{
    float step;

    switch (g_control_param_index)
    {
        case 0:
            step = long_step ? 1.0f : 0.1f;
            g_control_param.target += (float)dir * step;
            break;
        case 1:
            step = long_step ? 10.0f : 1.0f;
            g_control_param.kp += (float)dir * step;
            break;
        case 2:
            step = long_step ? 1.0f : 0.1f;
            g_control_param.kd += (float)dir * step;
            break;
        case 3:
            step = long_step ? 5.0f : 0.5f;
            g_control_param.ki += (float)dir * step;
            break;
        case 4:
            step = long_step ? 5.0f : 1.0f;
            g_control_param.leg_angle += (float)dir * step;
            break;
        case 5:
            step = long_step ? 500.0f : 100.0f;
            g_control_param.duty_max = (int16_t)((float)g_control_param.duty_max
                                                 + (float)dir * step);
            break;
        case 6:
        default:
            if (!long_step)
            {
                g_control_param.dir = (int8_t)(-g_control_param.dir);
            }
            break;
    }

    balance_set_param(&g_control_param);
    balance_get_param(&g_control_param);
    menu_control_param_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Balance Param 页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     KEY1(P20_6) 向上=数值增加，KEY2(P20_7) 向下=数值减少，
//              KEY3 切字段，KEY4 保存并返回；长按连续调节。
// 实现来源     混合：balance_set_param / balance_save（自写平衡模块）+ 菜单（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_control_param_key(uint8_t event)
{
    if (event & MENU_EVENT_UP)
    {
        menu_control_param_step(1, 0);
    }

    if (event & MENU_EVENT_UP_LONG)
    {
        menu_control_param_step(1, 1);
    }

    if (event & MENU_EVENT_DOWN)
    {
        menu_control_param_step(-1, 0);
    }

    if (event & MENU_EVENT_DOWN_LONG)
    {
        menu_control_param_step(-1, 1);
    }

    if (event & MENU_EVENT_OK)
    {
        g_control_param_index = (uint8_t)((g_control_param_index + 1) % 7);
        menu_control_param_tick();
    }

    if (event & MENU_EVENT_BACK)
    {
        screen_clear_line(14);
        screen_show_line(14, "Saving...");
        nav_control_stop();
        speed_control_stop_with_reason(SPEED_STOP_SAVE);
        balance_stop();                 /* Flash 写入会阻塞几十毫秒，先停控制 */
        balance_set_param(&g_control_param);
        if (balance_save() != 0)
        {
            screen_clear_line(14);
            screen_show_line(14, "SAVE FAIL");
            return 1;
        }
        menu_go_back();
        return 1;
    }

    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Speed Param 页单行显示
// 参数说明     index       字段序号
// 参数说明     line        屏幕行号
// 参数说明     text        显示文本
// 返回参数     void
// 使用示例     内部使用
// 备注信息     当前选中字段反色，其余字段清行后显示。
// 实现来源     自写：screen_show_line_highlight / screen_clear_line / screen_show_line
//-------------------------------------------------------------------------------------------------------------------
static void menu_speed_param_line(uint8_t index, uint8_t line, const char *text)
{
    if (index == g_speed_param_index)
    {
        screen_show_line_highlight(line, text);
    }
    else
    {
        screen_clear_line(line);
        screen_show_line(line, text);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Speed Param 页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 SpeedLoop -> Param 时调用
// 备注信息     从 speed_control 模块加载参数，选中第 0 项并刷新。
// 实现来源     混合：speed_control_get_param（自写速度环模块）+ screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_speed_param_draw(void)
{
    speed_control_get_param(&g_speed_param);
    g_speed_param_index = 0;

    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Speed Param");
    menu_speed_param_tick();

    screen_clear_line(14);
    screen_show_line(14, "K1/2:+- K3:Next K4:Save&Back");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Speed Param 页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     每次按键后或 tick 调用
// 备注信息     显示 Spd/Kp/Ki/Kd/OutRate 五项。
// 实现来源     自写：snprintf + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_speed_param_tick(void)
{
    char t[8];
    char text[32];

    menu_servo_trim_text(t, sizeof(t), g_speed_param.target_rpm * SPEED_RPM_TO_MMS / 10.0f);
    snprintf(text, sizeof(text), "Spd   : %s cm/s", t);
    menu_speed_param_line(0, 2, text);

    menu_speed_float_text(t, sizeof(t), g_speed_param.kp);
    snprintf(text, sizeof(text), "Kp    : %s", t);
    menu_speed_param_line(1, 3, text);

    menu_speed_float_text(t, sizeof(t), g_speed_param.ki);
    snprintf(text, sizeof(text), "Ki    : %s", t);
    menu_speed_param_line(2, 4, text);

    menu_speed_float_text(t, sizeof(t), g_speed_param.kd);
    snprintf(text, sizeof(text), "Kd    : %s", t);
    menu_speed_param_line(3, 5, text);

    snprintf(text, sizeof(text), "OutRate: %d", (int)(g_speed_param.out_rate + 0.5f));
    menu_speed_param_line(4, 6, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Speed Param 页步进调整
// 参数说明     dir          +1=增加，-1=减少
// 参数说明     long_step    0=短按步长，1=长按步长
// 返回参数     void
// 使用示例     menu_speed_param_step(1, 0);
// 备注信息     按当前字段选择步长，修改后交给 speed_control_set_param 限幅。
// 实现来源     混合：speed_control_set_param / speed_control_get_param（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_speed_param_step(int8_t dir, uint8_t long_step)
{
    float step;

    switch (g_speed_param_index)
    {
        case 0:
            step = long_step ? 10.0f : 1.0f;
            g_speed_param.target_rpm += (float)dir * step * 10.0f / SPEED_RPM_TO_MMS;
            break;
        case 1:
            step = long_step ? 0.01f : 0.001f;
            g_speed_param.kp += (float)dir * step;
            break;
        case 2:
            step = long_step ? 0.05f : 0.005f;
            g_speed_param.ki += (float)dir * step;
            break;
        case 3:
            step = long_step ? 0.01f : 0.001f;
            g_speed_param.kd += (float)dir * step;
            break;
        case 4:
        default:
            step = long_step ? 10.0f : 1.0f;
            g_speed_param.out_rate += (float)dir * step;
            break;
    }

    speed_control_set_param(&g_speed_param);
    speed_control_get_param(&g_speed_param);
    menu_speed_param_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Speed Param 页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     KEY1 增加、KEY2 减少，KEY3 切字段，KEY4 保存到 DFlash page 4 并返回。
// 实现来源     混合：speed_control_set_param / speed_control_save（自写）+ 菜单（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_speed_param_key(uint8_t event)
{
    if (event & MENU_EVENT_UP)
    {
        menu_speed_param_step(1, 0);
    }

    if (event & MENU_EVENT_UP_LONG)
    {
        menu_speed_param_step(1, 1);
    }

    if (event & MENU_EVENT_DOWN)
    {
        menu_speed_param_step(-1, 0);
    }

    if (event & MENU_EVENT_DOWN_LONG)
    {
        menu_speed_param_step(-1, 1);
    }

    if (event & MENU_EVENT_OK)
    {
        g_speed_param_index = (uint8_t)((g_speed_param_index + 1) % 5);
        menu_speed_param_tick();
    }

    if (event & MENU_EVENT_BACK)
    {
        screen_clear_line(14);
        screen_show_line(14, "Saving...");
        nav_control_stop();
        speed_control_stop_with_reason(SPEED_STOP_SAVE);
        speed_control_set_param(&g_speed_param);
        if (speed_control_save() != 0)
        {
            screen_clear_line(14);
            screen_show_line(14, "SAVE FAIL");
            return 1;
        }
        menu_go_back();
        return 1;
    }

    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Motor 按钮：开始运行
// 参数说明     void
// 返回参数     void
// 使用示例     由 Motor 菜单 Start 项调用
// 备注信息     当前按参数栏速度做开环运行；以后控制小车时，把这里替换成控制环启动。
// 实现来源     混合：motor_set_duty（自写电机模块）+ 菜单动作（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_motor_start(void)
{
    balance_stop();
    g_motor_run = 1;
    motor_set_duty(g_motor_param_duty, g_motor_param_duty);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Motor 按钮：暂停
// 参数说明     void
// 返回参数     void
// 使用示例     由 Motor 菜单 Pause 项调用
// 备注信息     发 0 占空比并清除运行标志。
// 实现来源     混合：motor_set_duty（自写电机模块）+ 菜单动作（自写）
//-------------------------------------------------------------------------------------------------------------------
static void menu_motor_pause(void)
{
    g_motor_run = 0;
    motor_set_duty(0, 0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Motor 列表页状态行刷新
// 参数说明     void
// 返回参数     void
// 使用示例     只在 Motor 列表页 tick 中调用
// 备注信息     第 14 行显示是否在运行和通信在线状态。
// 实现来源     自写：motor_get_data / motor_get_duty + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_motor_list_tick(void)
{
    motor_data_t data;
    int16_t duty_left;
    int16_t duty_right;
    char text[32];

    motor_get_data(&data);
    motor_get_duty(&duty_left, &duty_right);

    snprintf(text, sizeof(text), "Run:%s ON:%u",
             ((duty_left != 0) || (duty_right != 0)) ? "YES" : "NO",
             (unsigned int)data.online);

    screen_clear_line(14);
    screen_show_line(14, text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Motor 列表页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     只处理 BACK：退出 Motor 菜单前先归零；UP/DOWN/OK 交给默认列表导航。
// 实现来源     混合：motor_set_duty（自写电机模块）+ menu_go_back（自写菜单）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_motor_list_key(uint8_t event)
{
    if (event & MENU_EVENT_BACK)
    {
        g_motor_run = 0;
        motor_set_duty(0, 0);
        menu_go_back();
        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Motor 参数页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 Motor → Parameter 时调用
// 备注信息     清屏、画标题并刷新一次速度参数。
// 实现来源     自写：screen_* + menu_motor_param_tick
//-------------------------------------------------------------------------------------------------------------------
static void menu_motor_param_draw(void)
{
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Motor Parameter");
    menu_motor_param_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Motor 参数页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     进入页面和每次按键后调用
// 备注信息     显示速度参数。
// 实现来源     自写：snprintf + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_motor_param_tick(void)
{
    char text[32];

    snprintf(text, sizeof(text), "Speed: %d (%d%%)",
             (int)g_motor_param_duty, (int)(g_motor_param_duty / 100));
    screen_clear_line(2);
    screen_show_line(2, text);

    screen_clear_line(5);
    screen_show_line(5, "KEY1/2: +/-  KEY4: Save");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Motor 参数页步进调整
// 参数说明     step        调整量，正数增加、负数减少
// 返回参数     void
// 使用示例     menu_motor_param_step(100);
// 备注信息     统一做加减、0~5000 限幅和刷新，供四个按键分支复用。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static void menu_motor_param_step(int16_t step)
{
    g_motor_param_duty += step;

    if (g_motor_param_duty > SETTINGS_MOTOR_DUTY_MAX)
    {
        g_motor_param_duty = SETTINGS_MOTOR_DUTY_MAX;
    }
    else if (g_motor_param_duty < 0)
    {
        g_motor_param_duty = 0;
    }

    menu_motor_param_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Motor 参数页按键处理
// 参数说明     event       菜单事件位
// 返回参数     uint8_t     1=已处理，0=未处理
// 使用示例     由 menu_update() 调用
// 备注信息     短按调 1%（100），长按调 10%（1000），范围 0~5000；
//              KEY4 保存到 DFlash 并返回，运行中会立即应用新速度。
// 实现来源     混合：settings_set_motor_duty / settings_save / motor_set_duty（自写）
//-------------------------------------------------------------------------------------------------------------------
static uint8_t menu_motor_param_key(uint8_t event)
{
    if (event & MENU_EVENT_UP)
    {
        menu_motor_param_step(100);
        return 1;
    }

    if (event & MENU_EVENT_UP_LONG)
    {
        menu_motor_param_step(1000);
        return 1;
    }

    if (event & MENU_EVENT_DOWN)
    {
        menu_motor_param_step(-100);
        return 1;
    }

    if (event & MENU_EVENT_DOWN_LONG)
    {
        menu_motor_param_step(-1000);
        return 1;
    }

    if (event & MENU_EVENT_BACK)
    {
        screen_clear_line(14);
        screen_show_line(14, "Saving...");

        settings_set_motor_duty((uint16_t)g_motor_param_duty);
        settings_save();

        if (g_motor_run)
        {
            motor_set_duty(g_motor_param_duty, g_motor_param_duty);
        }

        menu_go_back();
        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Motor 状态页整页绘制
// 参数说明     void
// 返回参数     void
// 使用示例     进入 Motor → Status 时调用
// 备注信息     清屏、画标题并立即刷新状态。
// 实现来源     自写：screen_* + menu_motor_status_tick
//-------------------------------------------------------------------------------------------------------------------
static void menu_motor_status_draw(void)
{
    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, "Motor Status");
    menu_motor_status_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Motor 状态页刷新
// 参数说明     void
// 返回参数     void
// 使用示例     Motor 状态页 tick 中调用
// 备注信息     显示初始化、通信在线、目标占空比、左右速度和运行状态。
// 实现来源     自写：motor_get_data / motor_get_duty / motor_is_ready + screen_*
//-------------------------------------------------------------------------------------------------------------------
static void menu_motor_status_tick(void)
{
    motor_data_t data;
    int16_t duty_left;
    int16_t duty_right;
    char text[32];

    motor_get_data(&data);
    motor_get_duty(&duty_left, &duty_right);

    screen_clear_line(2);
    snprintf(text, sizeof(text), "Init  : %s", motor_is_ready() ? "OK" : "NO");
    screen_show_line(2, text);

    screen_clear_line(3);
    snprintf(text, sizeof(text), "Online: %u", (unsigned int)data.online);
    screen_show_line(3, text);

    screen_clear_line(4);
    snprintf(text, sizeof(text), "Duty  : %d", (int)duty_left);
    screen_show_line(4, text);

    screen_clear_line(5);
    snprintf(text, sizeof(text), "L     : %d rpm", (int)data.left_speed);
    screen_show_line(5, text);

    screen_clear_line(6);
    snprintf(text, sizeof(text), "R     : %d rpm", (int)data.right_speed);
    screen_show_line(6, text);

    screen_clear_line(7);
    snprintf(text, sizeof(text), "Run   : %s",
             ((duty_left != 0) || (duty_right != 0)) ? "YES" : "NO");
    screen_show_line(7, text);

    screen_clear_line(14);
    screen_show_line(14, "KEY4: Back");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     绘制当前菜单页
// 参数说明     void
// 返回参数     void
// 使用示例     menu_draw();
// 备注信息     有自定义 draw 回调时优先调用；否则整屏重绘列表。
//              SPI 写屏阻塞，只能主循环调用。
// 实现来源     自写：依赖 screen_*，不直接调用逐飞库
//-------------------------------------------------------------------------------------------------------------------
static void menu_draw(void)
{
    const menu_page_t *page = &menu_pages[current_page];
    uint8_t i;

    if (page->draw != NULL)
    {
        page->draw();
        return;
    }

    screen_clear();
    screen_show_line_highlight(MENU_LINE_TITLE, page->title);

    for (i = 0; i < page->count && i < MENU_ITEMS_MAX; i++)
    {
        uint8_t line = (uint8_t)(MENU_LINE_FIRST_ITEM + i);

        if (i == current_index)
        {
            screen_show_line_highlight(line, page->items[i].name);
        }
        else
        {
            screen_clear_line(line);
            screen_show_line(line, page->items[i].name);
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     返回上一级菜单
// 参数说明     void
// 返回参数     void
// 使用示例     在按键处理或 count==0 页面返回时调用
// 备注信息     从返回栈弹出一级并重绘；栈空时不做任何操作。
// 实现来源     自写：菜单返回栈
//-------------------------------------------------------------------------------------------------------------------
static void menu_go_back(void)
{
    if (stack_top > 0)
    {
        stack_top--;
        current_page = page_stack[stack_top];
        current_index = index_stack[stack_top];
        menu_draw();
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     菜单初始化
// 参数说明     void
// 返回参数     void
// 使用示例     menu_init();
// 备注信息     初始化按键（key_init(10)），清空导航状态并绘制根菜单。
//              放在 screen/imu 初始化之后、启动 10ms PIT 之前调用。
// 实现来源     混合：key_init（逐飞库）+ 导航状态与绘制（自写）
//-------------------------------------------------------------------------------------------------------------------
void menu_init(void)
{
    key_init(10);

    current_page = PAGE_ROOT;
    current_index = 0;
    stack_top = 0;
    menu_event = 0;

    g_motor_param_duty = (int16_t)settings_get_motor_duty();
    g_motor_run = 0;

    menu_draw();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     菜单主循环更新
// 参数说明     void
// 返回参数     void
// 使用示例     while (TRUE) { menu_update(); system_delay_ms(5); }
// 备注信息     读取并清除按键事件，处理一次导航并重绘。屏幕刷新为阻塞操作，
//              只能放主循环，不要在中断中调用。
// 实现来源     自写：中断开关用逐飞库 interrupt_global_disable / interrupt_global_enable
//-------------------------------------------------------------------------------------------------------------------
void menu_update(void)
{
    const menu_page_t *page;
    const menu_item_t *item;
    uint8_t event;
    uint32 primask;

    primask = interrupt_global_disable();
    event = menu_event;
    menu_event = 0;
    interrupt_global_enable(primask);

    if (event == 0)
    {
        return;
    }

    page = &menu_pages[current_page];

    if ((page->key_handler != NULL) && (page->key_handler(event) != 0))
    {
        return;
    }

    if (page->count == 0)
    {
        if (event & MENU_EVENT_BACK)
        {
            menu_go_back();
        }
        else if ((event & MENU_EVENT_OK) && (page->ok_action != NULL))
        {
            page->ok_action();
        }
        return;
    }

    if (event & MENU_EVENT_UP)
    {
        current_index = (current_index == 0) ? (uint8_t)(page->count - 1) : (uint8_t)(current_index - 1);
        menu_draw();
    }
    else if (event & MENU_EVENT_DOWN)
    {
        current_index = (uint8_t)((current_index + 1 >= page->count) ? 0 : (current_index + 1));
        menu_draw();
    }
    else if (event & MENU_EVENT_OK)
    {
        item = &page->items[current_index];

        if (item->type == MENU_ITEM_SUBMENU && item->child_page < PAGE_COUNT && stack_top < MENU_STACK_MAX)
        {
            page_stack[stack_top] = current_page;
            index_stack[stack_top] = current_index;
            stack_top++;

            current_page = item->child_page;
            current_index = 0;
            menu_draw();
        }
        else if (item->type == MENU_ITEM_ACTION && item->action != NULL)
        {
            item->action();
        }
    }
    else if (event & MENU_EVENT_BACK)
    {
        menu_go_back();
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     菜单周期刷新
// 参数说明     void
// 返回参数     void
// 使用示例     while (TRUE) { menu_update(); menu_tick(); system_delay_ms(5); }
// 备注信息     主循环每 5ms 调用一次，内部 20 分频，约 100ms 调用当前页的 tick 回调。
//              只有实现了 tick 的回调（如 IMU 页）才会刷新。不要在中断中调用。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void menu_tick(void)
{
    static uint8_t divider = 0;
    const menu_page_t *page;

    divider++;
    if (divider < MENU_TICK_DIVIDER)
    {
        return;
    }
    divider = 0;

    page = &menu_pages[current_page];
    if (page->tick != NULL)
    {
        page->tick();
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     菜单按键扫描（中断中调用）
// 参数说明     void
// 返回参数     void
// 使用示例     在 10ms PIT 中断中调用 menu_key_scan_isr();
// 备注信息     调用 key_scanner() 并把 4 个按键的短按事件锁存到 menu_event。
//              短按状态只保持一个扫描周期，必须在中断里读取。
// 实现来源     混合：key_scanner / key_get_state / key_clear_state（逐飞库）+ 事件锁存（自写）
//-------------------------------------------------------------------------------------------------------------------
void menu_key_scan_isr(void)
{
    key_scanner();

    if (key_get_state(MENU_KEY_UP) == KEY_SHORT_PRESS)
    {
        menu_event |= MENU_EVENT_UP;
        key_clear_state(MENU_KEY_UP);
    }
    else if (key_get_state(MENU_KEY_DOWN) == KEY_SHORT_PRESS)
    {
        menu_event |= MENU_EVENT_DOWN;
        key_clear_state(MENU_KEY_DOWN);
    }
    else if (key_get_state(MENU_KEY_OK) == KEY_SHORT_PRESS)
    {
        menu_event |= MENU_EVENT_OK;
        key_clear_state(MENU_KEY_OK);
    }
    else if (key_get_state(MENU_KEY_BACK) == KEY_SHORT_PRESS)
    {
        menu_event |= MENU_EVENT_BACK;
        key_clear_state(MENU_KEY_BACK);
    }

    /* 长按 UP：库在 1s 置 KEY_LONG_PRESS，再等 500ms，合计约 1.5s 后每 500ms 触发一次 */
    if (key_get_state(MENU_KEY_UP) == KEY_LONG_PRESS)
    {
        if (g_long_delay[0] < MENU_KEY_LONG_DELAY)
        {
            g_long_delay[0]++;
            if (g_long_delay[0] == MENU_KEY_LONG_DELAY)
            {
                menu_event |= MENU_EVENT_UP_LONG;   // 约 1.5s，第一次 +10
            }
        }
        else
        {
            g_long_repeat[0]++;
            if (g_long_repeat[0] >= MENU_KEY_LONG_REPEAT)
            {
                g_long_repeat[0] = 0;
                menu_event |= MENU_EVENT_UP_LONG;   // 之后每 500ms +10
            }
        }
    }
    else
    {
        g_long_delay[0] = 0;
        g_long_repeat[0] = 0;
    }

    /* 长按 DOWN */
    if (key_get_state(MENU_KEY_DOWN) == KEY_LONG_PRESS)
    {
        if (g_long_delay[1] < MENU_KEY_LONG_DELAY)
        {
            g_long_delay[1]++;
            if (g_long_delay[1] == MENU_KEY_LONG_DELAY)
            {
                menu_event |= MENU_EVENT_DOWN_LONG; // 约 1.5s，第一次 -10
            }
        }
        else
        {
            g_long_repeat[1]++;
            if (g_long_repeat[1] >= MENU_KEY_LONG_REPEAT)
            {
                g_long_repeat[1] = 0;
                menu_event |= MENU_EVENT_DOWN_LONG; // 之后每 500ms -10
            }
        }
    }
    else
    {
        g_long_delay[1] = 0;
        g_long_repeat[1] = 0;
    }

    /* 长按 OK（KEY3）：释放前只触发一次，用于 IMU 零偏校准 */
    if (key_get_state(MENU_KEY_OK) == KEY_LONG_PRESS)
    {
        if (!g_ok_long_used)
        {
            if (g_ok_long_delay < MENU_KEY_LONG_DELAY)
            {
                g_ok_long_delay++;
            }

            if (g_ok_long_delay >= MENU_KEY_LONG_DELAY)
            {
                menu_event |= MENU_EVENT_OK_LONG;
                g_ok_long_used = 1;
            }
        }
    }
    else
    {
        g_ok_long_delay = 0;
        g_ok_long_used = 0;
    }
}