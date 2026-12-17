/*
 * imu.c
 *
 * IMU660RA 采样与姿态解算：2ms 中断读取、Mahony 四元数输出 roll/pitch/yaw。
 * 零偏由 IMU 页长按 KEY3 主动校准并保存 DFlash page 2，上电直接加载。
 */

#include "imu.h"
#include <math.h>
#include <string.h>

#define IMU_G_TO_MPS2           (9.80665f)  // 1 g = 9.80665 m/s2
#define IMU_RAD_TO_DEG          (57.29578f) // 弧度转角度
#define IMU_DEG_TO_RAD          (0.01745329f)// 角度转弧度
#define IMU_DT                  ((float)IMU_SAMPLE_PERIOD_MS / 1000.0f) // 采样周期，2ms
#define IMU_INIT_SAMPLES        (500)       // 初始姿态估计样本数，2ms x 500 = 1s
#define IMU_GYRO_CAL_SAMPLES    (1000)      // 主动零偏校准样本数，2ms x 1000 = 2s
#define IMU_MAHONY_KP           (0.7f)      // Mahony 比例增益，与学长一致
#define IMU_MAHONY_KI           (0.005f)    // Mahony 积分增益，与学长一致
#define IMU_ACC_NORM_MIN        (0.01f)     // 加速度模长小于该值时不更新姿态

#define IMU_BIAS_PAGE           (2)         // DFlash 第 2 页：陀螺零偏
#define IMU_BIAS_MAGIC          (0x494D5542)// "IMUB"
#define IMU_BIAS_WORDS          (5)         // magic + 3 轴零偏 + check

typedef enum
{
    IMU_CAL_INIT_EST = 0,   // 上电初始姿态估计（只估 roll/pitch）
    IMU_CAL_GYRO_BIAS,      // 主动陀螺零偏校准（IMU 页长按 KEY3 触发）
    IMU_CAL_NORMAL          // 正常运行
} imu_cal_state_t;

typedef struct
{
    float q[4];             // 四元数：q0=w, q1=x, q2=y, q3=z
    float integral_fb[3];   // Mahony 误差积分
    float euler[3];         // roll / pitch / yaw，单位 deg
    float last_yaw;         // 上一次原始 yaw，用于 unwrap
    float kp;
    float ki;
} imu_mahony_t;

typedef struct
{
    uint32_t magic;
    int32_t bias_x1000[3];  // 三轴零偏 ×1000，单位 deg/s
    uint32_t check;
} imu_bias_settings_t;

static volatile imu_data_t g_imu;
static imu_mahony_t g_mahony;
static imu_cal_state_t g_cal_state;
static uint32_t g_sample_count;
static float g_acc_sum[3];
static float g_gyro_sum[3];
static float g_gyro_bias[3];
static uint8_t g_sensor_ok;
static uint8_t g_bias_valid;
static volatile uint8_t g_bias_save_pending;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算零偏参数校验值
// 参数说明     settings    零偏结构体指针
// 返回参数     uint32_t    校验值
// 使用示例     内部使用
// 备注信息     按字移位累加 magic 和 3 轴零偏，不包含最后的 check。
// 实现来源     自写：与 speed_control_checksum 同思路
//-------------------------------------------------------------------------------------------------------------------
static uint32_t imu_bias_checksum(const imu_bias_settings_t *settings)
{
    const uint32_t *p = (const uint32_t *)settings;
    uint32_t sum = 0;
    uint8_t i;

    for (i = 0; i < (IMU_BIAS_WORDS - 1); i++)
    {
        sum = (sum << 1) + p[i];
    }

    return sum;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从 DFlash 加载陀螺零偏
// 参数说明     void
// 返回参数     void
// 使用示例     imu_init() 内部调用
// 备注信息     读取 page 2 并校验；无效时零偏置 0 且 bias_valid=0。
// 实现来源     混合：flash_read_page（逐飞库）+ 校验与默认值（自写）
//-------------------------------------------------------------------------------------------------------------------
static void imu_bias_load(void)
{
    imu_bias_settings_t settings;
    uint8_t i;

    for (i = 0; i < 3; i++)
    {
        g_gyro_bias[i] = 0.0f;
    }
    g_bias_valid = 0;

    flash_read_page(0, IMU_BIAS_PAGE, (uint32 *)&settings, IMU_BIAS_WORDS);

    if ((settings.magic != IMU_BIAS_MAGIC)
        || (settings.check != imu_bias_checksum(&settings)))
    {
        return;
    }

    for (i = 0; i < 3; i++)
    {
        g_gyro_bias[i] = (float)settings.bias_x1000[i] / 1000.0f;
    }
    g_bias_valid = 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     保存陀螺零偏到 DFlash
// 参数说明     void
// 返回参数     void
// 使用示例     imu_poll() 内部调用
// 备注信息     擦除 page 2 并写 5 个 uint32，写后回读校验；失败不重试。
// 实现来源     混合：flash_erase_page / flash_write_page / flash_read_page（逐飞库）
//              + 打包与校验（自写）
//-------------------------------------------------------------------------------------------------------------------
static void imu_bias_save(void)
{
    imu_bias_settings_t settings;
    imu_bias_settings_t verify;
    uint8_t i;
    float bias;

    memset(&settings, 0, sizeof(settings));
    settings.magic = IMU_BIAS_MAGIC;

    for (i = 0; i < 3; i++)
    {
        bias = g_gyro_bias[i];
        settings.bias_x1000[i] = (int32_t)(bias * 1000.0f
                                            + ((bias >= 0.0f) ? 0.5f : -0.5f));
    }

    settings.check = imu_bias_checksum(&settings);

    flash_erase_page(0, IMU_BIAS_PAGE);
    flash_write_page(0, IMU_BIAS_PAGE, (const uint32 *)&settings, IMU_BIAS_WORDS);

    flash_read_page(0, IMU_BIAS_PAGE, (uint32 *)&verify, IMU_BIAS_WORDS);
    if ((verify.magic == IMU_BIAS_MAGIC)
        && (verify.check == imu_bias_checksum(&verify)))
    {
        /* 回读校验通过，保持 bias_valid=1 */
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     用 roll/pitch 构造 yaw=0 的初始四元数
// 参数说明     roll_rad    横滚角，单位 rad
// 参数说明     pitch_rad   俯仰角，单位 rad
// 返回参数     void
// 使用示例     imu_set_quat_from_roll_pitch(roll_rad, pitch_rad);
// 备注信息     四元数顺序 q0=w、q1=x、q2=y、q3=z；yaw 固定为 0。
//              公式与学长 set_mahony_initial_estimation 一致（cy=1, sy=0）。
// 实现来源     学长 imu.c 的 set_mahony_initial_estimation（改写为 float 参数）
//-------------------------------------------------------------------------------------------------------------------
static void imu_set_quat_from_roll_pitch(float roll_rad, float pitch_rad)
{
    float cr = cosf(roll_rad * 0.5f);
    float sr = sinf(roll_rad * 0.5f);
    float cp = cosf(pitch_rad * 0.5f);
    float sp = sinf(pitch_rad * 0.5f);

    g_mahony.q[0] = cr * cp;
    g_mahony.q[1] = sr * cp;
    g_mahony.q[2] = cr * sp;
    g_mahony.q[3] = -sr * sp;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Mahony 滤波器初始化
// 参数说明     void
// 返回参数     void
// 使用示例     imu_init() 内部调用
// 备注信息     四元数置为单位四元数，清误差积分和欧拉角。
// 实现来源     学长 mahony_filter.c 的 Mahony_Init（自写简化）
//-------------------------------------------------------------------------------------------------------------------
static void imu_mahony_init(void)
{
    uint8_t i;

    g_mahony.q[0] = 1.0f;
    g_mahony.q[1] = 0.0f;
    g_mahony.q[2] = 0.0f;
    g_mahony.q[3] = 0.0f;

    for (i = 0; i < 3; i++)
    {
        g_mahony.integral_fb[i] = 0.0f;
        g_mahony.euler[i] = 0.0f;
    }

    g_mahony.last_yaw = 0.0f;
    g_mahony.kp = IMU_MAHONY_KP;
    g_mahony.ki = IMU_MAHONY_KI;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Mahony 四元数姿态更新
// 参数说明     gyro        车体角速度，单位 deg/s，已扣零偏
// 参数说明     acc         车体加速度，单位 m/s2
// 返回参数     void
// 使用示例     imu_mahony_update(gyro_corr, data.acc);
// 备注信息     用加速度计修正 roll/pitch，ez 固定为 0 不修正 yaw；
//              四元数一阶积分后归一化，输出 roll/pitch/yaw 并做 yaw unwrap。
//              公式与参数来自学长 mahony_filter.c，改用 float 以利用 TC377 单精度 FPU。
// 实现来源     学长 mahony_filter.c 的 Mahony_Update（改写为 float）
//-------------------------------------------------------------------------------------------------------------------
static void imu_mahony_update(const float gyro[3], const float acc[3])
{
    float gx = gyro[0] * IMU_DEG_TO_RAD;
    float gy = gyro[1] * IMU_DEG_TO_RAD;
    float gz = gyro[2] * IMU_DEG_TO_RAD;
    float ax = acc[0];
    float ay = acc[1];
    float az = acc[2];
    float norm;
    float vx;
    float vy;
    float vz;
    float ex;
    float ey;
    float ez = 0.0f;        // 不使用加速度计修正 yaw
    float q0_last;
    float q1_last;
    float q2_last;
    float q3_last;
    float q0;
    float q1;
    float q2;
    float q3;
    float half_dt = 0.5f * IMU_DT;
    float roll;
    float pitch;
    float pitch_arg;
    float yaw_raw;
    float delta;
    float yaw_out;

    norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm < IMU_ACC_NORM_MIN)
    {
        return;
    }

    ax /= norm;
    ay /= norm;
    az /= norm;

    /* 将重力方向从导航坐标系转到机体坐标系 */
    vx = 2.0f * (g_mahony.q[1] * g_mahony.q[3] - g_mahony.q[0] * g_mahony.q[2]);
    vy = 2.0f * (g_mahony.q[0] * g_mahony.q[1] + g_mahony.q[2] * g_mahony.q[3]);
    vz = g_mahony.q[0] * g_mahony.q[0] - g_mahony.q[1] * g_mahony.q[1]
         - g_mahony.q[2] * g_mahony.q[2] + g_mahony.q[3] * g_mahony.q[3];

    /* 加速度计测量值与估计值的叉积误差 */
    ex = ay * vz - az * vy;
    ey = az * vx - ax * vz;

    if (g_mahony.ki > 0.0f)
    {
        g_mahony.integral_fb[0] += g_mahony.ki * ex * IMU_DT;
        g_mahony.integral_fb[1] += g_mahony.ki * ey * IMU_DT;
        g_mahony.integral_fb[2] += g_mahony.ki * ez * IMU_DT;

        gx += g_mahony.integral_fb[0];
        gy += g_mahony.integral_fb[1];
        gz += g_mahony.integral_fb[2];
    }

    gx += g_mahony.kp * ex;
    gy += g_mahony.kp * ey;
    gz += g_mahony.kp * ez;

    q0_last = g_mahony.q[0];
    q1_last = g_mahony.q[1];
    q2_last = g_mahony.q[2];
    q3_last = g_mahony.q[3];

    q0 = q0_last + (-q1_last * gx - q2_last * gy - q3_last * gz) * half_dt;
    q1 = q1_last + ( q0_last * gx + q2_last * gz - q3_last * gy) * half_dt;
    q2 = q2_last + ( q0_last * gy - q1_last * gz + q3_last * gx) * half_dt;
    q3 = q3_last + ( q0_last * gz + q1_last * gy - q2_last * gx) * half_dt;

    norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm < 1.0e-6f)
    {
        return;
    }

    g_mahony.q[0] = q0 / norm;
    g_mahony.q[1] = q1 / norm;
    g_mahony.q[2] = q2 / norm;
    g_mahony.q[3] = q3 / norm;

    q0 = g_mahony.q[0];
    q1 = g_mahony.q[1];
    q2 = g_mahony.q[2];
    q3 = g_mahony.q[3];

    roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                  q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * IMU_RAD_TO_DEG;

    pitch_arg = 2.0f * (q0 * q2 - q1 * q3);
    if (pitch_arg > 1.0f)
    {
        pitch_arg = 1.0f;
    }
    else if (pitch_arg < -1.0f)
    {
        pitch_arg = -1.0f;
    }
    pitch = asinf(pitch_arg) * IMU_RAD_TO_DEG;

    yaw_raw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                     1.0f - 2.0f * (q2 * q2 + q3 * q3)) * IMU_RAD_TO_DEG;

    /* yaw unwrap：把 atan2 的 ±180 跳变还原为连续累计角 */
    delta = yaw_raw - g_mahony.last_yaw;
    if (delta > 180.0f)
    {
        delta -= 360.0f;
    }
    else if (delta < -180.0f)
    {
        delta += 360.0f;
    }

    yaw_out = g_mahony.euler[2] + delta;
    if (yaw_out > 360.0f)
    {
        yaw_out -= 360.0f;
    }
    else if (yaw_out < -360.0f)
    {
        yaw_out += 360.0f;
    }

    g_mahony.euler[0] = roll;
    g_mahony.euler[1] = pitch;
    g_mahony.euler[2] = yaw_out;
    g_mahony.last_yaw = yaw_raw;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     陀螺仪初始化
// 参数说明     void
// 返回参数     void
// 使用示例     imu_init();
// 备注信息     调用逐飞 imu660ra_init()，使用默认 SPI0 引脚：
//              SPC=P20_11、SDI=P20_14、SDO=P20_12、CS=P20_13。
//              从 DFlash page 2 加载已保存的陀螺零偏；无效时零偏按 0 处理。
//              上电只做 500 样本初始姿态估计（约 1s），不做零偏校准。
//              必须在启动 IMU 采样 PIT 之前调用。
// 实现来源     混合：imu660ra_init / flash_read_page（逐飞库）+ 校准与零偏加载（自写）
//-------------------------------------------------------------------------------------------------------------------
void imu_init(void)
{
    uint8_t i;

    for (i = 0; i < 3; i++)
    {
        g_imu.acc[i] = 0.0f;
        g_imu.gyro[i] = 0.0f;
        g_acc_sum[i] = 0.0f;
        g_gyro_sum[i] = 0.0f;
    }

    g_imu.roll = 0.0f;
    g_imu.pitch = 0.0f;
    g_imu.yaw = 0.0f;
    g_imu.roll_rate = 0.0f;
    g_imu.pitch_rate = 0.0f;
    g_imu.yaw_rate = 0.0f;
    g_imu.calibrating = 0;
    g_imu.ready = 0;
    g_imu.bias_valid = 0;

    g_cal_state = IMU_CAL_INIT_EST;
    g_sample_count = 0;
    g_bias_save_pending = 0;
    imu_mahony_init();

    g_sensor_ok = (imu660ra_init() == 0) ? 1 : 0;
    if (g_sensor_ok)
    {
        imu_bias_load();
        g_imu.bias_valid = g_bias_valid;
        g_imu.calibrating = 1;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     陀螺仪采样与姿态更新
// 参数说明     void
// 返回参数     void
// 使用示例     在 2ms PIT 中断中调用 imu_update();
// 备注信息     读取加速度和角速度原始值并换算为 m/s2 / deg/s。
//              上电状态机：500 样本初始姿态 → 正常运行；
//              主动校准状态机：1000 样本求零偏 → 清 yaw → 正常运行。
//              正常后做 Mahony 更新，输出 roll/pitch/yaw 和校准后的角速度。
//              坐标映射：模块绕 Z 顺时针 90 度安装、正面朝下；
//              车 X 前=+AY，车 Y 左=+AX，车 Z 上=-AZ；绕车 X=+GY，绕车 Y=+GX，绕车 Z=-GZ。
// 实现来源     混合：imu660ra_get_acc / imu660ra_get_gyro / transition（逐飞库）
//              + 坐标映射、初始姿态与 Mahony 姿态解算（自写，参考学长 mahony_filter.c）
//-------------------------------------------------------------------------------------------------------------------
void imu_update(void)
{
    imu_data_t data;
    float gyro_corr[3];
    float avg[3];
    float roll_rad;
    float pitch_rad;
    uint8_t i;

    if (!g_sensor_ok)
    {
        return;
    }

    imu660ra_get_acc();
    imu660ra_get_gyro();

    /* 模块坐标 -> 车体坐标：车 X 前 / Y 左 / Z 上 */
    data.acc[0] =  imu660ra_acc_transition(imu660ra_acc_y) * IMU_G_TO_MPS2;   // 前 = +AY
    data.acc[1] =  imu660ra_acc_transition(imu660ra_acc_x) * IMU_G_TO_MPS2;   // 左 = +AX
    data.acc[2] = -imu660ra_acc_transition(imu660ra_acc_z) * IMU_G_TO_MPS2;   // 上 = -AZ

    data.gyro[0] =  imu660ra_gyro_transition(imu660ra_gyro_y);                // 绕 X = +GY
    data.gyro[1] =  imu660ra_gyro_transition(imu660ra_gyro_x);                // 绕 Y = +GX
    data.gyro[2] = -imu660ra_gyro_transition(imu660ra_gyro_z);                // 绕 Z = -GZ

    data.roll = g_mahony.euler[0];
    data.pitch = g_mahony.euler[1];
    data.yaw = g_mahony.euler[2];
    data.roll_rate = data.gyro[0];
    data.pitch_rate = data.gyro[1];
    data.yaw_rate = data.gyro[2];
    data.calibrating = 1;
    data.ready = 0;
    data.bias_valid = g_bias_valid;

    if (g_cal_state == IMU_CAL_INIT_EST)
    {
        for (i = 0; i < 3; i++)
        {
            g_acc_sum[i] += data.acc[i];
        }
        g_sample_count++;

        if (g_sample_count >= IMU_INIT_SAMPLES)
        {
            for (i = 0; i < 3; i++)
            {
                avg[i] = g_acc_sum[i] / (float)IMU_INIT_SAMPLES;
            }

            roll_rad = atan2f(avg[1], avg[2]);
            pitch_rad = atan2f(-avg[0], sqrtf(avg[1] * avg[1] + avg[2] * avg[2]));

            imu_set_quat_from_roll_pitch(roll_rad, pitch_rad);
            g_mahony.euler[0] = roll_rad * IMU_RAD_TO_DEG;
            g_mahony.euler[1] = pitch_rad * IMU_RAD_TO_DEG;
            g_mahony.euler[2] = 0.0f;
            g_mahony.last_yaw = 0.0f;

            g_cal_state = IMU_CAL_NORMAL;
            g_sample_count = 0;

            data.roll = g_mahony.euler[0];
            data.pitch = g_mahony.euler[1];
            data.yaw = 0.0f;
            data.calibrating = 0;
            data.ready = 1;
        }
    }
    else if (g_cal_state == IMU_CAL_GYRO_BIAS)
    {
        for (i = 0; i < 3; i++)
        {
            g_gyro_sum[i] += data.gyro[i];
        }
        g_sample_count++;

        if (g_sample_count >= IMU_GYRO_CAL_SAMPLES)
        {
            for (i = 0; i < 3; i++)
            {
                g_gyro_bias[i] = g_gyro_sum[i] / (float)IMU_GYRO_CAL_SAMPLES;
            }

            /* 保持当前 roll/pitch，yaw 清零并重新开始累计 */
            roll_rad = g_mahony.euler[0] * IMU_DEG_TO_RAD;
            pitch_rad = g_mahony.euler[1] * IMU_DEG_TO_RAD;
            imu_set_quat_from_roll_pitch(roll_rad, pitch_rad);
            g_mahony.last_yaw = 0.0f;
            g_mahony.euler[2] = 0.0f;

            g_cal_state = IMU_CAL_NORMAL;
            g_sample_count = 0;
            g_bias_valid = 1;
            g_bias_save_pending = 1;

            data.yaw = 0.0f;
            data.calibrating = 0;
            data.ready = 1;
            data.bias_valid = 1;
        }
    }
    else
    {
        for (i = 0; i < 3; i++)
        {
            gyro_corr[i] = data.gyro[i] - g_gyro_bias[i];
        }

        imu_mahony_update(gyro_corr, data.acc);

        data.roll = g_mahony.euler[0];
        data.pitch = g_mahony.euler[1];
        data.yaw = g_mahony.euler[2];
        data.roll_rate = gyro_corr[0];
        data.pitch_rate = gyro_corr[1];
        data.yaw_rate = gyro_corr[2];
        data.calibrating = 0;
        data.ready = 1;
    }

    g_imu = data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取陀螺仪快照
// 参数说明     out         输出数据结构指针，不能为 NULL
// 返回参数     void
// 使用示例     imu_data_t d; imu_get_data(&d);
// 备注信息     关中断拷贝快照，保证本次读到的数据来自同一次采样。
//              主循环调用；不要在中断中调用。
// 实现来源     自写：中断开关用逐飞库 interrupt_global_disable / interrupt_global_enable
//-------------------------------------------------------------------------------------------------------------------
void imu_get_data(imu_data_t *out)
{
    uint32 primask;

    if (out == NULL)
    {
        return;
    }

    primask = interrupt_global_disable();
    *out = g_imu;
    interrupt_global_enable(primask);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动主动零偏校准
// 参数说明     void
// 返回参数     void
// 使用示例     IMU 页长按 KEY3 调用 imu_calibrate_start();
// 备注信息     只在正常运行状态接受；关中断切换到零偏校准状态，
//              清采样计数与累加和，采 1000 个样本（2s）后更新零偏并清零 yaw。
//              主循环调用；不要在中断中调用。
// 实现来源     参考学长 imu_start_auto_gyro_calibration（自写，改为非阻塞并保存零偏）
//-------------------------------------------------------------------------------------------------------------------
void imu_calibrate_start(void)
{
    uint32 primask;
    uint8_t i;

    if (!g_sensor_ok)
    {
        return;
    }

    primask = interrupt_global_disable();

    if (g_cal_state == IMU_CAL_NORMAL)
    {
        g_cal_state = IMU_CAL_GYRO_BIAS;
        g_sample_count = 0;
        for (i = 0; i < 3; i++)
        {
            g_gyro_sum[i] = 0.0f;
        }

        g_imu.calibrating = 1;
        g_imu.ready = 0;
    }

    interrupt_global_enable(primask);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将当前 yaw 清零
// 参数说明     void
// 返回参数     void
// 使用示例     IMU 页短按 KEY3 调用 imu_yaw_zero();
// 备注信息     保持当前 roll/pitch 不变，重新构造 yaw=0 的四元数，并把输出 yaw 清零。
//              关中断执行，避免与 2ms 的 imu_update() 竞争。
//              校准中不允许清零；主循环调用，不要在中断中调用。
// 实现来源     参考学长 mahony_filter.c 的 Mahony_Reset_Yaw，改为互斥访问（自写）
//-------------------------------------------------------------------------------------------------------------------
void imu_yaw_zero(void)
{
    uint32 primask;
    float roll_rad;
    float pitch_rad;

    if (!g_sensor_ok)
    {
        return;
    }

    primask = interrupt_global_disable();

    if (g_cal_state == IMU_CAL_NORMAL)
    {
        roll_rad = g_mahony.euler[0] * IMU_DEG_TO_RAD;
        pitch_rad = g_mahony.euler[1] * IMU_DEG_TO_RAD;
        imu_set_quat_from_roll_pitch(roll_rad, pitch_rad);
        g_mahony.last_yaw = 0.0f;
        g_mahony.euler[2] = 0.0f;
        g_imu.yaw = 0.0f;
    }

    interrupt_global_enable(primask);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU 周期任务
// 参数说明     void
// 返回参数     void
// 使用示例     主循环中调用 imu_poll();
// 备注信息     主动零偏校准完成后把新的三轴零偏写入 DFlash page 2；
//              Flash 擦写耗时几十毫秒，只在主循环调用，不要在中断中调用。
// 实现来源     混合：flash_erase_page / flash_write_page / flash_read_page（逐飞库）
//              + 打包与校验（自写）
//-------------------------------------------------------------------------------------------------------------------
void imu_poll(void)
{
    if (!g_bias_save_pending)
    {
        return;
    }

    if (g_cal_state != IMU_CAL_NORMAL)
    {
        return;
    }

    g_bias_save_pending = 0;
    imu_bias_save();
}