/*
 * leg_test.h
 *
 * 轮腿连贯测试：四条腿依次 / 左右两两，验证舵机行程和四档速度。
 */

#ifndef CODE_LEG_TEST_H_
#define CODE_LEG_TEST_H_

#include "zf_common_headfile.h"

typedef enum
{
    LEG_TEST_SEQ = 0,   // 四条腿依次：LF -> LB -> RF -> RB
    LEG_TEST_PAIR       // 左右两两：左侧 -> 右侧
} leg_test_mode_t;

typedef struct
{
    uint8_t running;    // 1=运行中
    uint8_t done;       // 1=整套动作完成
    uint8_t mode;       // leg_test_mode_t
    uint8_t leg;        // SEQ: 0~3；PAIR: 0=左 1=右
    uint8_t action;     // 0~3，四个动作
    uint8_t waiting;    // 1=1s 间隔等待
    float angle;        // 当前命令角
    float speed;        // 当前速度，度/秒
} leg_test_status_t;

void leg_test_start(leg_test_mode_t mode);
void leg_test_stop(void);
void leg_test_poll(void);
void leg_test_get_status(leg_test_status_t *out);

#endif
