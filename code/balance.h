/*
 * balance.h
 *
 * 两轮站立平衡：单环 PD+I，固定腿姿，参数存 DFlash page 3。
 */

#ifndef CODE_BALANCE_H_
#define CODE_BALANCE_H_

#include "zf_common_headfile.h"

#define BALANCE_PAGE            (3)             // DFlash 第 3 页（0=settings，1=servo trim，2 保留）
#define BALANCE_MAGIC           (0x42414C4E)    // "BALN"

typedef struct
{
    float target;       // 目标俯仰角，deg
    float kp;           // 角度比例，duty/deg
    float kd;           // 角速度阻尼，duty/(deg/s)
    float ki;           // 积分，duty/(deg*s)
    float leg_angle;    // 四路舵机逻辑角，进入 Control 页时应用
    int16_t duty_max;   // 输出限幅，500~5000
    int8_t dir;         // 平衡输出方向，+1 或 -1
} balance_param_t;

typedef struct
{
    uint8_t enabled;    // 1=平衡运行中
    uint8_t loaded;     // 1=page 3 参数有效并已加载，0=使用默认值
    uint8_t fault;      // 0=无,1=IMU,2=电机离线,3=未放平,4=跌倒
    uint8_t warn;       // 0=无,1=速度帧超时（仅警告，不停机）
    float pitch;        // 当前俯仰角，deg
    float rate;         // 当前俯仰角速度，deg/s
    int16_t duty;       // 当前输出占空比
    float integral;     // 当前积分状态，deg*s
} balance_status_t;

// 返回：0=成功，1=IMU 未就绪，2=电机离线，3=未放平（|pitch-target|>15°）
uint8_t balance_start(void);
void balance_stop(void);
void balance_init(void);
void balance_poll(void);
void balance_get_status(balance_status_t *out);
void balance_get_param(balance_param_t *out);
void balance_set_param(const balance_param_t *param);
uint8_t balance_save(void);   // 0=完成，1=回读校验失败

#endif
