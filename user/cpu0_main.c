/*********************************************************************************************************************
* TC377 Opensourec Library 即（TC377 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC377 开源库的一部分
*
* TC377 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          cpu0_main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.10.2
* 适用平台          TC377TP
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-11-03       pudding            first version
************************************************=********************************************************************/
#include "zf_common_headfile.h"
#include "screen.h"
#include "menu.h"
#include "imu.h"
#include "init_window.h"
#include "wifi.h"
#include "motor.h"
#include "servo.h"
#include "leg_kinematics.h"
#include "leg_test.h"
#include "balance.h"
#include "speed_control.h"
#include "turn_control.h"
#include "ins.h"
#include "nav_control.h"
#include "wifi_scope.h"
#pragma section all "cpu0_dsram"
// 将本语句与#pragma section all restore语句之间的全局变量都放在CPU0的RAM中

// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设

// **************************** 代码区域 ****************************
int core0_main(void)
{
    clock_init();                   // 获取时钟频率<务必保留>
    debug_init();                   // 初始化默认调试串口（暂不接设备，保留以便后续调试）

    init_window_begin(3000);        // CPU0 初始化预算 3 秒；新增初始化按 init_window_has_time() 插入

    screen_show_boot_page();
    imu_init();
    wifi_config_init();             // 从 DFlash 加载 WiFi 目标 IP，首次上电写默认值
    motor_init();                   // UART3 460800，先发 0 占空比
    servo_init();                   // 四路舵机 50Hz，上电回中 90 度
    leg_kinematics_init();          // 缓存 x=0 逆解，不驱动舵机
    balance_init();                 // 从 DFlash page 3 加载平衡参数，默认不使能
    speed_control_init();           // 速度环默认参数，不启动
    turn_control_init();            // 转向环从 DFlash page 5 加载参数，不启动
    ins_init();                     // 航位推算位置清零
    nav_control_init();             // 从 DFlash page 6 加载目标点，不启动
    menu_init();

    if (!init_window_has_time())
    {
        screen_show_line(14, "INIT > 3s");  // 预算用完只提示，不阻断启动
    }

    cpu_wait_event_ready();         // 等待所有核心初始化完毕
    pit_ms_init(CCU60_CH0, 10);     // 10ms 按键扫描中断
    pit_ms_init(CCU60_CH1, IMU_SAMPLE_PERIOD_MS); // 2ms 陀螺仪采样中断

while (TRUE)
    {
        menu_update();
        balance_poll();             // 5ms 平衡 PD，先算占空比
        turn_control_poll();        // 5ms 转向差速，叠加在平衡 duty 上
        speed_control_poll();       // 5ms 调度，内部 20ms 算一次速度环
        leg_kinematics_poll();      // 5ms 平滑下发腿目标
        leg_test_poll();            // 5ms 轮腿连贯测试调度
        motor_poll();               // 10ms 发送占空比、更新速度/在线状态
        ins_poll();                 // 5ms 航位推算积分
        nav_control_poll();         // 20ms 目标点导航
        menu_tick();
        wifi_scope_poll();
        imu_poll();                  // 主动零偏校准完成后写 Flash
        system_delay_ms(5);
    }
}

#pragma section all restore
// **************************** 代码区域 ****************************

