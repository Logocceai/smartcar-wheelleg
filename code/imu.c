#include "imu.h"
#include <math.h>

#define IMU_G_TO_MPS2       (9.80665f)  // 1 g = 9.80665 m/s2
#define IMU_PITCH_DT        (0.01f)     // IMU 采样周期 10ms
#define IMU_PITCH_ALPHA     (0.98f)     // 互补滤波陀螺权重
#define IMU_RAD_TO_DEG      (57.29578f) // 弧度转角度

static volatile imu_data_t g_imu;
static float g_pitch;           // 互补滤波后的 pitch
static uint8_t g_pitch_valid;   // 1=已用加速度角初始化

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     陀螺仪初始化
// 参数说明     void
// 返回参数     void
// 使用示例     imu_init();
// 备注信息     调用逐飞 imu660ra_init()，使用默认 SPI0 引脚：
//              SPC=P20_11、SDI=P20_14、SDO=P20_12、CS=P20_13。
//              初始化约 256ms，内部含芯片 ID 自检；成功后 ready=1。
//              必须在启动 10ms IMU 采样 PIT 之前调用。
// 实现来源     逐飞库封装：imu660ra_init
//-------------------------------------------------------------------------------------------------------------------
void imu_init(void)
{
    uint8_t i;

    for (i = 0; i < 3; i++)
    {
        g_imu.acc[i] = 0.0f;
        g_imu.gyro[i] = 0.0f;
    }

    g_imu.pitch = 0.0f;
    g_imu.pitch_rate = 0.0f;
    g_pitch = 0.0f;
    g_pitch_valid = 0;

    g_imu.ready = (imu660ra_init() == 0) ? 1 : 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     陀螺仪采样更新
// 参数说明     void
// 返回参数     void
// 使用示例     在 10ms PIT 中断中调用 imu_update();
// 备注信息     读取加速度和角速度原始值并换算为 m/s2 / deg/s，写入内部快照。
//              单次 SPI 读取约 140us，只在 PIT 中断中调用。
//              同时用互补滤波计算 pitch/pitch_rate，供平衡控制使用。
//              坐标映射：模块绕 Z 顺时针 90 度安装、正面朝下；
//              车 X 前=+AY，车 Y 左=+AX，车 Z 上=-AZ；绕车 X=+GY，绕车 Y=+GX，绕车 Z=-GZ。
// 实现来源     混合：imu660ra_get_acc / imu660ra_get_gyro / transition（逐飞库）+ 坐标映射与单位换算（自写）
//-------------------------------------------------------------------------------------------------------------------
void imu_update(void)
{
    imu_data_t data;
    float acc_pitch;

    if (!g_imu.ready)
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

    /* 互补滤波：加速度角做长期修正，陀螺积分做短期响应 */
    acc_pitch = atan2f(-data.acc[0], data.acc[2]) * IMU_RAD_TO_DEG;

    if (!g_pitch_valid)
    {
        g_pitch = acc_pitch;
        g_pitch_valid = 1;
    }
    else
    {
        g_pitch = IMU_PITCH_ALPHA * (g_pitch + data.gyro[1] * IMU_PITCH_DT)
                  + (1.0f - IMU_PITCH_ALPHA) * acc_pitch;
    }

    data.pitch = g_pitch;
    data.pitch_rate = data.gyro[1];

    data.ready = 1;
    g_imu = data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取陀螺仪快照
// 参数说明     out         输出数据结构指针，不能为 NULL
// 返回参数     void
// 使用示例     imu_data_t d; imu_get_data(&d);
// 备注信息     关中断拷贝快照，保证本次读到的 6 轴数据来自同一次采样。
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
