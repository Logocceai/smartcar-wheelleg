/*
 * servo.h
 *
 * BDS300 舵机驱动：四路 50 Hz PWM，角度 0~180 对应脉宽 0.5~2.5 ms。
 * 当前软件限幅 60~120 度，确认机械限位后再放宽。
 */

#ifndef CODE_SERVO_H_
#define CODE_SERVO_H_

#include "zf_common_headfile.h"

#define SERVO_PWM_LF            (ATOM0_CH5_P02_5)   // 左前：原 RB 线
#define SERVO_PWM_RF            (ATOM2_CH3_P33_7)   // 右前：原 LB 线
#define SERVO_PWM_LB            (ATOM0_CH4_P02_4)   // 左后：原 RF 线
#define SERVO_PWM_RB            (ATOM2_CH2_P33_6)   // 右后：原 LF 线

#define SERVO_FREQ              (50)                // 50 Hz，周期 20 ms
#define SERVO_DUTY_MIN          (250)               // 0.5 ms 对应占空比
#define SERVO_DUTY_MAX          (1250)              // 2.5 ms 对应占空比
#define SERVO_LOGICAL_MIN       (20.0f)             // 菜单/控制逻辑角下限
#define SERVO_LOGICAL_MAX       (110.0f)            // 菜单/控制逻辑角上限
#define SERVO_OUTPUT_MIN        (0.0f)              // 实际输出脉宽角安全下限
#define SERVO_OUTPUT_MAX        (180.0f)            // 实际输出脉宽角安全上限
#define SERVO_ANGLE_CENTER      (90.0f)             // 中位

// 每路机械零点补偿默认值：实际输出 = 逻辑角 + trim
// 数值 = 腿在机械 90 度时菜单显示的角度 - 90
#define SERVO_TRIM_DEFAULT_LF   (-15.0f)            // 前轮固定，标定值
#define SERVO_TRIM_DEFAULT_RF   (11.5f)             // 前轮固定，标定值
#define SERVO_TRIM_DEFAULT_LB   (0.0f)              // 后轮已重新较零
#define SERVO_TRIM_DEFAULT_RB   (0.0f)              // 后轮已重新较零
#define SERVO_TRIM_LOAD_ENABLE  (1)                 // 1=上电从 DFlash page 1 加载 trim

#define SERVO_TRIM_MIN          (-90.0f)            // trim 可调下限
#define SERVO_TRIM_MAX          (90.0f)             // trim 可调上限

// 每路方向：+1=逻辑角增大时输出角增大，-1=反向
#define SERVO_DIR_LF            (-1)                // 左前舵机安装方向相反
#define SERVO_DIR_RF            (1)
#define SERVO_DIR_LB            (1)
#define SERVO_DIR_RB            (-1)                // 右后舵机安装方向相反
#define SERVO_TRIM_MAGIC        (0x54524D53)        // "TRMS"
#define SERVO_TRIM_PAGE         (1)                 // DFlash 第 1 页

typedef enum
{
    SERVO_LF = 0,       // 左前
    SERVO_RF,           // 右前
    SERVO_LB,           // 左后
    SERVO_RB,           // 右后
    SERVO_COUNT
} servo_id_enum;

void servo_init(void);
void servo_set_angle(servo_id_enum id, float angle);
void servo_set_all(float lf, float rf, float lb, float rb);
void servo_center_all(void);
float servo_get_angle(servo_id_enum id);
void servo_trim_load(void);
uint8_t servo_trim_save(void);
float servo_get_trim(servo_id_enum id);
void servo_set_trim(servo_id_enum id, float trim);

#endif
