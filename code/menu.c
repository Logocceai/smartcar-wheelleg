#include "menu.h"
#include "screen.h"
#include "imu.h"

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
    void (*draw)(void);     // 自定义整页绘制，NULL 走默认列表
    void (*tick)(void);     // 周期刷新，NULL 不刷新
} menu_page_t;

enum
{
    PAGE_ROOT = 0,
    PAGE_IMU,
    PAGE_ABOUT,
    PAGE_COUNT
};

static void menu_action_stub(void);
static void menu_imu_draw(void);
static void menu_imu_tick(void);

static const menu_item_t root_items[] =
{
    {"IMU",   MENU_ITEM_SUBMENU, PAGE_IMU,   NULL},
    {"About", MENU_ITEM_SUBMENU, PAGE_ABOUT, NULL},
};

static const menu_item_t about_items[] =
{
    {"Version v0.1", MENU_ITEM_ACTION, MENU_ITEM_NONE, menu_action_stub},
    {"Build TC377",  MENU_ITEM_ACTION, MENU_ITEM_NONE, menu_action_stub},
};

static const menu_page_t menu_pages[PAGE_COUNT] =
{
    {"WheelLeg", root_items,  2, NULL,           NULL},
    {"IMU",      NULL,        0, menu_imu_draw,  menu_imu_tick},
    {"About",    about_items, 2, NULL,           NULL},
};

static const char *const acc_label[3]  = {"AX", "AY", "AZ"};
static const char *const gyro_label[3] = {"GX", "GY", "GZ"};

static uint8_t current_page;
static uint8_t current_index;
static uint8_t page_stack[MENU_STACK_MAX];
static uint8_t index_stack[MENU_STACK_MAX];
static uint8_t stack_top;
static volatile uint8_t menu_event;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     动作占位函数
// 参数说明     void
// 返回参数     void
// 使用示例     菜单项 action 指针指向本函数
// 备注信息     第一版仅验证菜单导航，不触发任何控制动作。
// 实现来源     自写占位函数
//-------------------------------------------------------------------------------------------------------------------
static void menu_action_stub(void)
{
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
    menu_imu_tick();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU 页数值刷新
// 参数说明     void
// 返回参数     void
// 使用示例     menu_imu_tick();
// 备注信息     按行增量刷新 3 轴加速度和 3 轴角速度，约 10Hz 调用。
//              初始化失败时只显示 IMU INIT FAIL。不要在中断中调用。
// 实现来源     自写：imu_get_data + screen_*，不直接调用逐飞库
//-------------------------------------------------------------------------------------------------------------------
static void menu_imu_tick(void)
{
    imu_data_t data;
    uint8_t i;
    uint8_t line;
    uint16_t y;

    imu_get_data(&data);

    if (!data.ready)
    {
        screen_clear_line(2);
        screen_show_line(2, "IMU INIT FAIL");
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

    if (page->count == 0)
    {
        if (event & MENU_EVENT_BACK)
        {
            if (stack_top > 0)
            {
                stack_top--;
                current_page = page_stack[stack_top];
                current_index = index_stack[stack_top];
                menu_draw();
            }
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
        if (stack_top > 0)
        {
            stack_top--;
            current_page = page_stack[stack_top];
            current_index = index_stack[stack_top];
            menu_draw();
        }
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
}