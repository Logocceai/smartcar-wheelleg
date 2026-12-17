/*
 * nav_control.c
 *
 * 多目标点顺序导航：INS 位置 -> 当前目标航向 -> 转向环；
 * 到达一个点后切换到下一个，到达最后一个点后速度目标 0、转向目标 0。
 */

#include "nav_control.h"
#include "balance.h"
#include "ins.h"
#include "speed_control.h"
#include "turn_control.h"
#include <math.h>
#include <string.h>

#define NAV_SETTINGS_WORDS      (2 + NAV_MAX_POINTS * 3 + 1) // magic + count + 10 点×3 + check
#define NAV_OLD_WORDS           (5)         // 旧单目标点：magic + X/Y/R + check

typedef struct
{
    uint32_t magic;
    int32_t count;
    int32_t point[NAV_MAX_POINTS][3];   // [i][0]=X mm, [1]=Y mm, [2]=R mm
    uint32_t check;
} nav_settings_t;

typedef struct
{
    uint32_t magic;
    int32_t target_x_mm;
    int32_t target_y_mm;
    int32_t arrive_r_mm;
    uint32_t check;
} nav_settings_v1_t;

static nav_settings_t g_settings;
static nav_point_t g_points[NAV_MAX_POINTS];
static uint8_t g_count;
static nav_control_status_t g_status;
static uint8_t g_index;
static uint8_t g_div;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算导航参数校验值
// 参数说明     words       参数结构体起始字地址
// 参数说明     count       总字数，包含最后的 check
// 返回参数     uint32_t    校验值
// 使用示例     内部使用
// 备注信息     按字移位累加前 count-1 个字，不包含 check。
// 实现来源     自写：与 speed_control_checksum 同思路
//-------------------------------------------------------------------------------------------------------------------
static uint32_t nav_control_checksum(const uint32_t *words, uint8_t count)
{
    uint32_t sum = 0;
    uint8_t i;

    for (i = 0; i < (uint8_t)(count - 1); i++)
    {
        sum = (sum << 1) + words[i];
    }

    return sum;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     单个目标点限幅
// 参数说明     point       目标点指针
// 返回参数     void
// 使用示例     内部使用
// 备注信息     X/Y 限 ±20m，到达半径限 1~500cm，防止菜单误输入。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static void nav_control_clamp_point(nav_point_t *point)
{
    if (point->target_x < -20000.0f)
    {
        point->target_x = -20000.0f;
    }
    else if (point->target_x > 20000.0f)
    {
        point->target_x = 20000.0f;
    }

    if (point->target_y < -20000.0f)
    {
        point->target_y = -20000.0f;
    }
    else if (point->target_y > 20000.0f)
    {
        point->target_y = 20000.0f;
    }

    if (point->arrive_r < 10.0f)
    {
        point->arrive_r = 10.0f;
    }
    else if (point->arrive_r > 5000.0f)
    {
        point->arrive_r = 5000.0f;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置默认目标点列表
// 参数说明     void
// 返回参数     void
// 使用示例     内部使用
// 备注信息     只有一个 Point1：(100cm, 0, 15cm)。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
static void nav_control_defaults(void)
{
    g_count = 1;
    g_points[0].target_x = NAV_TARGET_X_DEFAULT;
    g_points[0].target_y = NAV_TARGET_Y_DEFAULT;
    g_points[0].arrive_r = NAV_ARRIVE_R_DEFAULT;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从 DFlash 加载目标点列表
// 参数说明     void
// 返回参数     void
// 使用示例     nav_control_init() 内部调用
// 备注信息     优先读新格式（NAV7）；无效时尝试旧单目标点格式（NAV6），
//              转成 Point1；都无效时使用默认点。
// 实现来源     混合：flash_read_page（逐飞库）+ 校验、旧格式兼容与默认值（自写）
//-------------------------------------------------------------------------------------------------------------------
static void nav_control_load(void)
{
    nav_settings_v1_t old_settings;
    uint8_t i;

    flash_read_page(0, NAV_PAGE, (uint32 *)&g_settings, NAV_SETTINGS_WORDS);

    if ((g_settings.magic == NAV_MAGIC)
        && (g_settings.check == nav_control_checksum((const uint32_t *)&g_settings,
                                                      NAV_SETTINGS_WORDS)))
    {
        if ((g_settings.count < 1) || (g_settings.count > NAV_MAX_POINTS))
        {
            nav_control_defaults();
            return;
        }

        g_count = (uint8_t)g_settings.count;
        for (i = 0; i < g_count; i++)
        {
            g_points[i].target_x = (float)g_settings.point[i][0];
            g_points[i].target_y = (float)g_settings.point[i][1];
            g_points[i].arrive_r = (float)g_settings.point[i][2];
            nav_control_clamp_point(&g_points[i]);
        }
        return;
    }

    /* 兼容旧单目标点格式 NAV6 -> Point1 */
    flash_read_page(0, NAV_PAGE, (uint32 *)&old_settings, NAV_OLD_WORDS);
    if ((old_settings.magic == NAV_OLD_MAGIC)
        && (old_settings.check == nav_control_checksum((const uint32_t *)&old_settings,
                                                       NAV_OLD_WORDS)))
    {
        g_count = 1;
        g_points[0].target_x = (float)old_settings.target_x_mm;
        g_points[0].target_y = (float)old_settings.target_y_mm;
        g_points[0].arrive_r = (float)old_settings.arrive_r_mm;
        nav_control_clamp_point(&g_points[0]);
        return;
    }

    nav_control_defaults();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     目标点导航初始化
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 中 ins_init() 之后调用 nav_control_init();
// 备注信息     从 DFlash page 6 加载目标点列表，清状态，不启动。
// 实现来源     混合：nav_control_load（自写）+ 状态清零（自写）
//-------------------------------------------------------------------------------------------------------------------
void nav_control_init(void)
{
    nav_control_load();

    g_status.state = NAV_STATE_STOP;
    g_status.point_index = 0;
    g_status.point_count = g_count;
    g_status.target_x = g_points[0].target_x;
    g_status.target_y = g_points[0].target_y;
    g_status.arrive_r = g_points[0].arrive_r;
    g_status.x = 0.0f;
    g_status.y = 0.0f;
    g_status.distance = 0.0f;
    g_status.target_heading = 0.0f;
    g_status.yaw = 0.0f;
    g_status.speed = 0.0f;
    g_index = 0;
    g_div = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动目标点导航
// 参数说明     void
// 返回参数     uint8_t     0=成功，1=平衡未使能，2=没有目标点
// 使用示例     Control -> Driving -> Start 在 balance/speed/turn 启动后调用
// 备注信息     从 Point1 开始，状态切到 RUN，第一次 poll 立即计算目标航向。
// 实现来源     混合：balance_get_status（自写）+ 状态初始化（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t nav_control_start(void)
{
    balance_status_t bst;

    balance_get_status(&bst);
    if (!bst.enabled)
    {
        return 1;
    }

    if (g_count < 1)
    {
        return 2;
    }

    g_index = 0;
    g_status.state = NAV_STATE_RUN;
    g_status.point_index = 0;
    g_status.point_count = g_count;
    g_status.target_x = g_points[0].target_x;
    g_status.target_y = g_points[0].target_y;
    g_status.arrive_r = g_points[0].arrive_r;
    g_status.distance = 0.0f;
    g_status.target_heading = 0.0f;
    g_div = (uint8_t)(NAV_DIV - 1);     // 第一次 poll 立即计算
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停止目标点导航
// 参数说明     void
// 返回参数     void
// 使用示例     Driving -> Stop、退出 Driving、平衡停止时调用
// 备注信息     只把导航状态置 STOP，不改速度/转向/平衡状态。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void nav_control_stop(void)
{
    g_status.state = NAV_STATE_STOP;
    g_div = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     目标点导航 20ms 调度
// 参数说明     void
// 返回参数     void
// 使用示例     主循环在 ins_poll() 之后调用 nav_control_poll();
// 备注信息     每 20ms 读取 INS 位置，计算到当前目标的 dx/dy/距离/目标航向：
//              - RUN 且距离 > ArriveR：更新转向目标 yaw；
//              - 到达当前点且还有下一个点：序号 +1，继续下一个目标；
//              - 到达最后一个点：切 ARRIVED，速度目标 0、转向 yaw 目标 0；
//              平衡停止时自动 nav_control_stop()。
// 实现来源     混合：ins_get_data / balance_get_status / turn_control_set_target_yaw /
//              speed_control_set_target_rpm（自写）+ 多目标点计算（自写）
//-------------------------------------------------------------------------------------------------------------------
void nav_control_poll(void)
{
    balance_status_t bst;
    ins_data_t ins;
    nav_point_t *point;
    float dx;
    float dy;
    float distance;
    float heading;

    if (g_status.state == NAV_STATE_STOP)
    {
        return;
    }

    balance_get_status(&bst);
    if (!bst.enabled)
    {
        nav_control_stop();
        return;
    }

    g_div++;
    if (g_div < NAV_DIV)
    {
        return;
    }
    g_div = 0;

    ins_get_data(&ins);

    if (g_index >= g_count)
    {
        g_index = (uint8_t)(g_count - 1);
    }

    g_status.x = ins.x;
    g_status.y = ins.y;
    g_status.yaw = ins.yaw;
    g_status.speed = ins.speed;
    g_status.point_count = g_count;

    if (g_status.state == NAV_STATE_RUN)
    {
        while (g_index < g_count)
        {
            point = &g_points[g_index];
            dx = point->target_x - ins.x;
            dy = point->target_y - ins.y;
            distance = sqrtf(dx * dx + dy * dy);

            if (distance <= point->arrive_r)
            {
                if ((uint8_t)(g_index + 1) < g_count)
                {
                    g_index++;
                    continue;
                }

                /* 到达最后一个目标点 */
                g_status.state = NAV_STATE_ARRIVED;
                g_status.point_index = g_index;
                g_status.target_x = point->target_x;
                g_status.target_y = point->target_y;
                g_status.arrive_r = point->arrive_r;
                g_status.distance = distance;
                g_status.target_heading = 0.0f;
                speed_control_set_target_rpm(0.0f);
                turn_control_set_target_yaw(0.0f);
                return;
            }

            heading = atan2f(dy, dx) * NAV_RAD_TO_DEG;
            g_status.point_index = g_index;
            g_status.target_x = point->target_x;
            g_status.target_y = point->target_y;
            g_status.arrive_r = point->arrive_r;
            g_status.distance = distance;
            g_status.target_heading = heading;
            turn_control_set_target_yaw(heading);
            return;
        }

        /* 理论上不会到这里；兜底按最后一点到达处理 */
        g_status.state = NAV_STATE_ARRIVED;
        g_status.target_heading = 0.0f;
        speed_control_set_target_rpm(0.0f);
        turn_control_set_target_yaw(0.0f);
    }
    else
    {
        point = &g_points[g_index];
        dx = point->target_x - ins.x;
        dy = point->target_y - ins.y;
        g_status.point_index = g_index;
        g_status.target_x = point->target_x;
        g_status.target_y = point->target_y;
        g_status.arrive_r = point->arrive_r;
        g_status.distance = sqrtf(dx * dx + dy * dy);
        g_status.target_heading = 0.0f;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取目标点数量
// 参数说明     void
// 返回参数     uint8_t     目标点数量 1~NAV_MAX_POINTS
// 使用示例     uint8_t n = nav_control_get_count();
// 备注信息     供菜单显示和遍历。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
uint8_t nav_control_get_count(void)
{
    return g_count;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取单个目标点
// 参数说明     index       目标点序号 0~count-1
// 参数说明     out         输出结构体指针，不能为 NULL
// 返回参数     uint8_t     0=成功，1=序号非法
// 使用示例     nav_point_t p; nav_control_get_point(0, &p);
// 备注信息     单位 mm。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
uint8_t nav_control_get_point(uint8_t index, nav_point_t *out)
{
    if ((out == NULL) || (index >= g_count))
    {
        return 1;
    }

    *out = g_points[index];
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置单个目标点
// 参数说明     index       目标点序号 0~count-1
// 参数说明     point       目标点参数指针
// 返回参数     uint8_t     0=成功，1=序号非法或空指针
// 使用示例     菜单编辑目标点后调用 nav_control_set_point(index, &p);
// 备注信息     自动限幅，只改 RAM；持久化调用 nav_control_save()。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
uint8_t nav_control_set_point(uint8_t index, const nav_point_t *point)
{
    if ((point == NULL) || (index >= g_count))
    {
        return 1;
    }

    g_points[index] = *point;
    nav_control_clamp_point(&g_points[index]);
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     新增目标点
// 参数说明     point       新目标点参数，NULL 时使用默认坐标 (0,0) 和默认半径
// 返回参数     uint8_t     0=成功，1=已满或参数非法
// 使用示例     nav_control_add_point(&p);
// 备注信息     追加到列表末尾；新点序号为旧 count。只改 RAM。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
uint8_t nav_control_add_point(const nav_point_t *point)
{
    if (g_count >= NAV_MAX_POINTS)
    {
        return 1;
    }

    if (point == NULL)
    {
        g_points[g_count].target_x = 0.0f;
        g_points[g_count].target_y = 0.0f;
        g_points[g_count].arrive_r = NAV_ARRIVE_R_DEFAULT;
    }
    else
    {
        g_points[g_count] = *point;
        nav_control_clamp_point(&g_points[g_count]);
    }

    g_count++;
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     删除目标点
// 参数说明     index       要删除的目标点序号 0~count-1
// 返回参数     uint8_t     0=成功，1=序号非法或只剩最后一个点
// 使用示例     nav_control_delete_point(0);
// 备注信息     删除后后面的点依次前移；至少保留 1 个目标点。只改 RAM。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
uint8_t nav_control_delete_point(uint8_t index)
{
    uint8_t i;

    if ((index >= g_count) || (g_count <= 1))
    {
        return 1;
    }

    for (i = index; i < (uint8_t)(g_count - 1); i++)
    {
        g_points[i] = g_points[i + 1];
    }

    g_count--;
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取目标点导航状态
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     nav_control_status_t s; nav_control_get_status(&s);
// 备注信息     供 Drive Status / Driving 列表显示。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void nav_control_get_status(nav_control_status_t *out)
{
    if (out == NULL)
    {
        return;
    }

    *out = g_status;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     保存目标点列表到 DFlash
// 参数说明     void
// 返回参数     uint8_t     0=完成，1=回读校验失败
// 使用示例     Target 列表页 KEY4 调用
// 备注信息     擦除 page 6 并写 magic + count + 10 个点(3 轴) + check，写后回读校验。
// 实现来源     混合：flash_erase_page / flash_write_page / flash_read_page（逐飞库）
//              + 打包与校验（自写）
//-------------------------------------------------------------------------------------------------------------------
uint8_t nav_control_save(void)
{
    uint8_t i;

    memset(&g_settings, 0, sizeof(g_settings));
    g_settings.magic = NAV_MAGIC;
    g_settings.count = (int32_t)g_count;

    for (i = 0; i < g_count; i++)
    {
        g_settings.point[i][0] = (int32_t)(g_points[i].target_x
                                           + ((g_points[i].target_x >= 0.0f) ? 0.5f : -0.5f));
        g_settings.point[i][1] = (int32_t)(g_points[i].target_y
                                           + ((g_points[i].target_y >= 0.0f) ? 0.5f : -0.5f));
        g_settings.point[i][2] = (int32_t)(g_points[i].arrive_r
                                           + ((g_points[i].arrive_r >= 0.0f) ? 0.5f : -0.5f));
    }

    g_settings.check = nav_control_checksum((const uint32_t *)&g_settings, NAV_SETTINGS_WORDS);

    flash_erase_page(0, NAV_PAGE);
    flash_write_page(0, NAV_PAGE, (const uint32 *)&g_settings, NAV_SETTINGS_WORDS);

    {
        nav_settings_t verify;
        flash_read_page(0, NAV_PAGE, (uint32 *)&verify, NAV_SETTINGS_WORDS);
        if ((verify.magic != NAV_MAGIC)
            || (verify.check != nav_control_checksum((const uint32_t *)&verify,
                                                      NAV_SETTINGS_WORDS)))
        {
            return 1;
        }
    }

    return 0;
}