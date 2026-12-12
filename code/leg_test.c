/*
 * leg_test.c
 *
 * 轮腿连贯测试：四条腿依次 / 左右两两，验证舵机行程和四档速度。
 * 5 ms 非阻塞调度；动作序列 90->30->75->20->45，回中后停 1 s。
 */

#include "leg_test.h"
#include "servo.h"

#define LEG_TEST_INTERVAL_MS    (1000)      // 每条腿/每侧之间的间隔
#define LEG_TEST_RETURN_SPEED   (300.0f)    // 回中速度，度/秒

// 四个动作的目标角：90 -> 30 -> 75 -> 20 -> 45
static const float leg_test_seq_angle[5] = {90.0f, 30.0f, 75.0f, 20.0f, 45.0f};

// 四档速度，从快到慢，对应四个动作
static const float leg_test_speed[4] = {300.0f, 180.0f, 90.0f, 45.0f};

// 依次测试的腿顺序：左前 -> 左后 -> 右前 -> 右后
static const servo_id_enum leg_test_order[4] = {SERVO_LF, SERVO_LB, SERVO_RF, SERVO_RB};

typedef enum
{
    LEG_TEST_PHASE_MOVE = 0,    // 正在走向当前动作目标
    LEG_TEST_PHASE_RETURN,      // 回中
    LEG_TEST_PHASE_WAIT,        // 1 s 间隔
    LEG_TEST_PHASE_DONE         // 完成
} leg_test_phase_t;

static leg_test_status_t g_leg_test;
static leg_test_phase_t g_phase;
static float g_target;
static uint32_t g_last_ms;
static uint32_t g_wait_start_ms;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把当前角度应用到当前测试的腿
// 参数说明     angle       目标命令角，单位度
// 返回参数     void
// 使用示例     内部使用
// 备注信息     SEQ 模式只动当前一条腿；PAIR 模式左侧动 LF+LB，右侧动 RF+RB。
// 实现来源     混合：servo_set_angle（自写舵机模块）+ 模式分支（自写）
//-------------------------------------------------------------------------------------------------------------------
static void leg_test_apply_current(float angle)
{
    if (g_leg_test.mode == LEG_TEST_SEQ)
    {
        servo_set_angle(leg_test_order[g_leg_test.leg], angle);
    }
    else
    {
        if (g_leg_test.leg == 0)
        {
            servo_set_angle(SERVO_LF, angle);
            servo_set_angle(SERVO_LB, angle);
        }
        else
        {
            servo_set_angle(SERVO_RF, angle);
            servo_set_angle(SERVO_RB, angle);
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把当前角度应用到四条腿
// 参数说明     angle       目标命令角，单位度
// 返回参数     void
// 使用示例     内部使用
// 备注信息     只在 PAIR 模式回中时使用：左右两侧一起回到 90 度。
// 实现来源     混合：servo_set_all（自写舵机模块）+ 测试收尾（自写）
//-------------------------------------------------------------------------------------------------------------------
static void leg_test_apply_all(float angle)
{
    servo_set_all(angle, angle, angle, angle);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动轮腿连贯测试
// 参数说明     mode        LEG_TEST_SEQ 或 LEG_TEST_PAIR
// 返回参数     void
// 使用示例     leg_test_start(LEG_TEST_SEQ);
// 备注信息     先把四条腿回逻辑 90 度，再从 90->30 开始；
//              SEQ 依次 LF/LB/RF/RB，PAIR 先左后右。
// 实现来源     混合：servo_set_all（自写舵机模块）+ 状态初始化（自写）
//-------------------------------------------------------------------------------------------------------------------
void leg_test_start(leg_test_mode_t mode)
{
    g_leg_test.mode = (uint8_t)mode;
    g_leg_test.running = 1;
    g_leg_test.done = 0;
    g_leg_test.leg = 0;
    g_leg_test.action = 0;
    g_leg_test.waiting = 0;
    g_leg_test.angle = SERVO_ANGLE_CENTER;
    g_leg_test.speed = leg_test_speed[0];
    g_target = leg_test_seq_angle[1];
    g_phase = LEG_TEST_PHASE_MOVE;
    g_last_ms = system_getval_ms();

    servo_set_all(SERVO_ANGLE_CENTER, SERVO_ANGLE_CENTER,
                  SERVO_ANGLE_CENTER, SERVO_ANGLE_CENTER);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停止轮腿测试
// 参数说明     void
// 返回参数     void
// 使用示例     KEY4 退出测试页时调用
// 备注信息     只清运行标志，舵机保持当前角度，不回中。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void leg_test_stop(void)
{
    g_leg_test.running = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     轮腿测试 5 ms 调度
// 参数说明     void
// 返回参数     void
// 使用示例     cpu0_main.c 主循环每 5 ms 调用
// 备注信息     按当前速度把命令角逐步推向目标；到达后切换动作、
//              回中或进入 1 s 间隔。dt 限 50 ms，避免主循环卡顿造成跳变。
// 实现来源     混合：system_getval_ms（逐飞库）+ servo_set_angle（自写）
//              + 状态机（自写）
//-------------------------------------------------------------------------------------------------------------------
void leg_test_poll(void)
{
    uint32_t now;
    uint32_t dt;
    float step;

    if (!g_leg_test.running)
    {
        return;
    }

    now = system_getval_ms();

    if (g_phase == LEG_TEST_PHASE_WAIT)
    {
        if ((uint32_t)(now - g_wait_start_ms) >= LEG_TEST_INTERVAL_MS)
        {
            if (g_leg_test.mode == LEG_TEST_SEQ)
            {
                g_leg_test.leg++;
                if (g_leg_test.leg >= 4)
                {
                    g_leg_test.leg = 3;
                    g_leg_test.running = 0;
                    g_leg_test.done = 1;
                    g_phase = LEG_TEST_PHASE_DONE;
                    return;
                }
            }
            else
            {
                g_leg_test.leg = 1;
            }

            g_leg_test.action = 0;
            g_leg_test.waiting = 0;
            g_leg_test.angle = SERVO_ANGLE_CENTER;
            g_leg_test.speed = leg_test_speed[0];
            g_target = leg_test_seq_angle[1];
            g_phase = LEG_TEST_PHASE_MOVE;
            g_last_ms = now;
            leg_test_apply_current(g_leg_test.angle);
        }
        return;
    }

    if (g_phase == LEG_TEST_PHASE_DONE)
    {
        return;
    }

    dt = (uint32_t)(now - g_last_ms);
    if (dt > 50)
    {
        dt = 50;
    }
    g_last_ms = now;

    step = g_leg_test.speed * (float)dt / 1000.0f;

    if (g_leg_test.angle < g_target)
    {
        g_leg_test.angle += step;
        if (g_leg_test.angle > g_target)
        {
            g_leg_test.angle = g_target;
        }
    }
    else if (g_leg_test.angle > g_target)
    {
        g_leg_test.angle -= step;
        if (g_leg_test.angle < g_target)
        {
            g_leg_test.angle = g_target;
        }
    }

    if ((g_phase == LEG_TEST_PHASE_RETURN) && (g_leg_test.mode == LEG_TEST_PAIR))
    {
        leg_test_apply_all(g_leg_test.angle);
    }
    else
    {
        leg_test_apply_current(g_leg_test.angle);
    }

    if (g_leg_test.angle != g_target)
    {
        return;
    }

    if (g_phase == LEG_TEST_PHASE_MOVE)
    {
        if (g_leg_test.action < 3)
        {
            g_leg_test.action++;
            g_target = leg_test_seq_angle[g_leg_test.action + 1];
            g_leg_test.speed = leg_test_speed[g_leg_test.action];
        }
        else
        {
            if ((g_leg_test.mode == LEG_TEST_PAIR) && (g_leg_test.leg == 0))
            {
                g_phase = LEG_TEST_PHASE_WAIT;
                g_wait_start_ms = now;
                g_leg_test.waiting = 1;
            }
            else
            {
                g_phase = LEG_TEST_PHASE_RETURN;
                g_target = SERVO_ANGLE_CENTER;
                g_leg_test.speed = LEG_TEST_RETURN_SPEED;
            }
        }
    }
    else if (g_phase == LEG_TEST_PHASE_RETURN)
    {
        if (g_leg_test.mode == LEG_TEST_SEQ)
        {
            g_phase = LEG_TEST_PHASE_WAIT;
            g_wait_start_ms = now;
            g_leg_test.waiting = 1;
        }
        else
        {
            g_leg_test.running = 0;
            g_leg_test.done = 1;
            g_phase = LEG_TEST_PHASE_DONE;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取轮腿测试状态快照
// 参数说明     out         输出结构体指针
// 返回参数     void
// 使用示例     leg_test_status_t st; leg_test_get_status(&st);
// 备注信息     供菜单页显示当前腿/动作/角度/速度，不阻塞。
// 实现来源     自写
//-------------------------------------------------------------------------------------------------------------------
void leg_test_get_status(leg_test_status_t *out)
{
    if (out == NULL)
    {
        return;
    }

    *out = g_leg_test;
}
