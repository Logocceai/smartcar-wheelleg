#include "screen.h"

#define SCREEN_LINE_HEIGHT  (16)    // 每行像素高度
#define SCREEN_LINE_MAX     (14)    // 最大行号（320 高，16 像素行高）
#define SCREEN_WIDTH        (240)   // 竖屏逻辑宽度
#define SCREEN_HEIGHT       (320)   // 竖屏逻辑高度
#define SCREEN_CHAR_WIDTH   (8)     // 8x16 字体宽度
#define SCREEN_CHAR_HEIGHT  (16)    // 8x16 字体高度
#define SCREEN_CHARS_MAX    (30)    // 一行最多 30 个字符

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     屏幕初始化
// 参数说明     void
// 返回参数     void
// 使用示例     screen_init();
// 备注信息     初始化 IPS200（SPI 模式）并清屏。只初始化硬件，不显示内容。
//              调用一次，放在主循环之前；不要在中断中调用。
// 实现来源     逐飞库封装：ips200_init / ips200_set_dir / ips200_set_color / ips200_clear
//-------------------------------------------------------------------------------------------------------------------
void screen_init(void)
{
    ips200_init(IPS200_TYPE_SPI);
    ips200_set_dir(IPS200_PORTAIT);
    ips200_set_color(RGB565_BLACK, RGB565_WHITE);
    ips200_clear();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清屏
// 参数说明     void
// 返回参数     void
// 使用示例     screen_clear();
// 备注信息     清空整屏。SPI 写屏为阻塞操作，不要在中断中调用。
// 实现来源     逐飞库封装：ips200_clear
//-------------------------------------------------------------------------------------------------------------------
void screen_clear(void)
{
    ips200_clear();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按行显示字符串
// 参数说明     line        行号，0~14，超出范围直接返回
// 参数说明     text        以 '\0' 结尾的字符串
// 返回参数     void
// 使用示例     screen_show_line(0, "wheelleg");
// 备注信息     行高 16 像素，从屏幕顶部开始；只做显示，不清屏。
//              主循环调用；SPI 写屏为阻塞操作，不要在中断中调用。
// 实现来源     逐飞库封装：ips200_show_string；行号与空指针检查为自写
//-------------------------------------------------------------------------------------------------------------------
void screen_show_line(uint8 line, const char *text)
{
    if (line > SCREEN_LINE_MAX || text == NULL)
    {
        return;
    }

    ips200_show_string(0, (uint16)(line * SCREEN_LINE_HEIGHT), text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     显示三行状态
// 参数说明     line1       第 0 行文本
// 参数说明     line2       第 1 行文本
// 参数说明     line3       第 2 行文本
// 返回参数     void
// 使用示例     screen_show_status("wheelleg", "IPS200 OK", "300MHz");
// 备注信息     等价于连续调用 screen_show_line(0/1/2, ...)。
// 实现来源     自写组合：调用本模块 screen_show_line，不直接调用逐飞库
//-------------------------------------------------------------------------------------------------------------------
void screen_show_status(const char *line1, const char *line2, const char *line3)
{
    screen_show_line(0, line1);
    screen_show_line(1, line2);
    screen_show_line(2, line3);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     显示开机页
// 参数说明     void
// 返回参数     void
// 使用示例     screen_show_boot_page();
// 备注信息     内部先调用 screen_init()，再显示固定三行。
//              上电后调用一次；菜单完成前作为临时启动页，后续可替换为自检页。
// 实现来源     自写组合：调用本模块 screen_init / screen_show_status
//-------------------------------------------------------------------------------------------------------------------
void screen_show_boot_page(void)
{
    screen_init();
    screen_show_status("wheelleg", "IPS200 SPI OK", "TC377 300MHz");
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在指定坐标显示字符串
// 参数说明     x           横坐标，0~239
// 参数说明     y           纵坐标，0~303（字符高 16）
// 参数说明     text        以 '\0' 结尾的字符串，最长 30 字符
// 返回参数     void
// 使用示例     screen_show_at(0, 32, "Balance");
// 备注信息     坐标越界直接返回；字符串超过可用宽度自动截断，避免驱动断言。
//              SPI 写屏为阻塞操作，不要在中断中调用。
// 实现来源     混合：ips200_show_string（逐飞库）+ 坐标检查/截断（自写）
//-------------------------------------------------------------------------------------------------------------------
void screen_show_at(uint16 x, uint16 y, const char *text)
{
    char buf[SCREEN_CHARS_MAX + 1];
    uint16 max_chars;
    uint16 len = 0;

    if (text == NULL || x >= SCREEN_WIDTH || y > (SCREEN_HEIGHT - SCREEN_CHAR_HEIGHT))
    {
        return;
    }

    max_chars = (SCREEN_WIDTH - x) / SCREEN_CHAR_WIDTH;
    if (max_chars > SCREEN_CHARS_MAX)
    {
        max_chars = SCREEN_CHARS_MAX;
    }

    while (text[len] != '\0' && len < max_chars)
    {
        buf[len] = text[len];
        len++;
    }
    buf[len] = '\0';

    if (len > 0)
    {
        ips200_show_string(x, y, buf);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清除一行
// 参数说明     line        行号，0~14
// 返回参数     void
// 使用示例     screen_clear_line(3);
// 备注信息     用 30 个空格覆盖整行，用于擦除旧内容。SPI 写屏为阻塞操作。
// 实现来源     自写组合：30 个空格 + ips200_show_string（逐飞库）
//-------------------------------------------------------------------------------------------------------------------
void screen_clear_line(uint8 line)
{
    char buf[SCREEN_CHARS_MAX + 1];
    uint8 i;

    if (line > SCREEN_LINE_MAX)
    {
        return;
    }

    for (i = 0; i < SCREEN_CHARS_MAX; i++)
    {
        buf[i] = ' ';
    }
    buf[SCREEN_CHARS_MAX] = '\0';

    ips200_show_string(0, (uint16)(line * SCREEN_LINE_HEIGHT), buf);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     反色显示一行
// 参数说明     line        行号，0~14
// 参数说明     text        以 '\0' 结尾的字符串，最长 30 字符
// 返回参数     void
// 使用示例     screen_show_line_highlight(2, "> Balance");
// 备注信息     字符串补空格到 30 字符后反色绘制，保证整行被覆盖；绘制后恢复原配色。
//              SPI 写屏为阻塞操作，不要在中断中调用。
// 实现来源     混合：ips200_set_color 反色 + ips200_show_string（逐飞库），补空格逻辑自写
//-------------------------------------------------------------------------------------------------------------------
void screen_show_line_highlight(uint8 line, const char *text)
{
    char buf[SCREEN_CHARS_MAX + 1];
    uint8 len = 0;

    if (line > SCREEN_LINE_MAX || text == NULL)
    {
        return;
    }

    while (text[len] != '\0' && len < SCREEN_CHARS_MAX)
    {
        buf[len] = text[len];
        len++;
    }
    while (len < SCREEN_CHARS_MAX)
    {
        buf[len] = ' ';
        len++;
    }
    buf[SCREEN_CHARS_MAX] = '\0';

    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_show_string(0, (uint16)(line * SCREEN_LINE_HEIGHT), buf);
    ips200_set_color(RGB565_BLACK, RGB565_WHITE);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在指定坐标显示浮点数
// 参数说明     x           横坐标，0~239
// 参数说明     y           纵坐标，0~303
// 参数说明     value       要显示的数值
// 参数说明     int_len     整数位数，1~8
// 参数说明     frac_len    小数位数，1~6
// 返回参数     void
// 使用示例     screen_show_float_at(32, 32, 1.234f, 2, 3);
// 备注信息     只写数字字符，不清行；刷新前先用 screen_clear_line() 擦除旧内容。
//              SPI 写屏为阻塞操作，不要在中断中调用。
//-------------------------------------------------------------------------------------------------------------------
void screen_show_float_at(uint16 x, uint16 y, float value, uint8 int_len, uint8 frac_len)
{
    if (x >= SCREEN_WIDTH || y > (SCREEN_HEIGHT - SCREEN_CHAR_HEIGHT))
    {
        return;
    }
    if (int_len < 1 || int_len > 8 || frac_len < 1 || frac_len > 6)
    {
        return;
    }

    ips200_show_float(x, y, (double)value, int_len, frac_len);
}