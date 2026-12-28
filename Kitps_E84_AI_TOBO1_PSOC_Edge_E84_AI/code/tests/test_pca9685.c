/*
 * PCA9685 驱动单元测试：寄存器配置、脉宽换算、写失败重试、驱动板掉电后重新初始化。
 * 总线用 stubs/pca9685_fake.c 模拟芯片寄存器。
 */
#include "test.h"
#include "main.h"
#include "logger.h"
#include "servo_out.h"
#include "pca9685.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

TEST_MAIN_DEFS

TIM_TypeDef stub_TIM2, stub_TIM3;
GPIO_TypeDef stub_GPIOA, stub_GPIOB, stub_GPIOC, stub_GPIOD;
TIM_HandleTypeDef htim2 = { &stub_TIM2, 0 }, htim3 = { &stub_TIM3, 0 }, htim6;
UART_HandleTypeDef huart1, huart2, huart3, huart4;
uint32_t stub_tick = 1000;
uint32_t stub_capture_value = 0;
void stub_set_compare(TIM_HandleTypeDef *h, uint32_t ch, uint32_t v) { (void)h; (void)ch; (void)v; }
void Error_Handler(void) { abort(); }

static int s_warns;
void Logger_Print(LogLevel_t level, const char *format, ...) { (void)format; if (level >= LOG_WARN) s_warns++; }

static uint32_t s_us[16];
static int s_fail;
void stub_pca_output(int ch, uint32_t us) { if (ch >= 0 && ch < 16) s_us[ch] = us; }
int  stub_pca_bus_ok(void) { return !s_fail; }
uint8_t stub_pca_reg(uint8_t reg);
void stub_pca_power_cycle(void);

static void poll_ms(uint32_t ms) { for (uint32_t i = 0; i < ms; i++) { stub_tick++; ServoOut_Poll(); } }

int main(void)
{
    printf("[pca9685]\n");
    ServoOut_SetGuard(1);
    ServoOut_Init();
    CHECK(ServoOut_Ready(), "driver board found");
    CHECK(stub_pca_reg(PCA9685_REG_PRESCALE) == 121, "prescale for 50 Hz, got %d", stub_pca_reg(PCA9685_REG_PRESCALE));
    CHECK(!(stub_pca_reg(PCA9685_REG_MODE1) & PCA9685_MODE1_SLEEP), "oscillator running");
    CHECK(stub_pca_reg(PCA9685_REG_MODE1) & PCA9685_MODE1_AI, "auto increment on");
    CHECK_NEAR(Pca9685_PeriodUs(), 20000, 50, "period about 20 ms");
    for (int ch = 0; ch < 16; ch++) CHECK(s_us[ch] == 0, "no pulse before the first command (ch %d)", ch);

    ServoOut_SetPulseUs(SERVO_OUT_RADAR, 1500);
    ServoOut_SetPulseUs(SERVO_OUT_CAM2_TILT, 2500);
    CHECK_NEAR(s_us[0], 1500, 6, "radar pulse");
    CHECK_NEAR(s_us[6], 2500, 6, "84E tilt pulse on channel 6");
    CHECK(s_us[7] == 0, "unused channel stays off");
    /* 起点错开：通道 6 从 6 × 512 开始，结束点仍在周期内 */
    uint16_t on6 = (uint16_t)(stub_pca_reg(PCA9685_REG_LED0_ON_L + 24) | (stub_pca_reg(PCA9685_REG_LED0_ON_L + 25) << 8));
    CHECK(on6 == 6 * PCA9685_STAGGER, "channel 6 staggered, on=%d", on6);

    extern int stub_pca_writes;
    int w0 = stub_pca_writes;
    ServoOut_SetPulseUs(SERVO_OUT_RADAR, 1499);   /* 和 1500 是同一个计数（约 4.9 us 一步），不用重写 */
    CHECK(stub_pca_writes == w0, "unchanged count is not rewritten");

    /* 断线：写失败，舵机停在最后的脉宽；接回后补发 */
    s_fail = 1;
    ServoOut_SetPulseUs(SERVO_OUT_RADAR, 2000);
    CHECK_NEAR(s_us[0], 1500, 6, "bus down: servo holds the last pulse");
    poll_ms(1500);
    CHECK(ServoOut_ErrorCount() > 0 && s_warns > 0, "error counted and logged");
    s_fail = 0;
    poll_ms(100);
    CHECK_NEAR(s_us[0], 2000, 6, "bus back: pending pulse delivered");
    CHECK_NEAR(s_us[6], 2500, 6, "other channels keep their pulse");

    /* 驱动板掉电重上电：寄存器回到睡眠，固件发现后重新初始化并补发全部角度 */
    stub_pca_power_cycle();
    for (int ch = 0; ch < 16; ch++) s_us[ch] = 0;
    poll_ms(1100);
    CHECK(stub_pca_reg(PCA9685_REG_PRESCALE) == 121, "reinitialized after power loss");
    CHECK_NEAR(s_us[0], 2000, 6, "radar pulse restored");
    CHECK_NEAR(s_us[6], 2500, 6, "84E tilt pulse restored");

    /* 组内错峰不占用雷达和识别轴；同轴更新不重置排队时间。 */
    ServoOut_SetPulseUs(SERVO_OUT_CAM0_PAN, 1500);
    ServoOut_SetPulseUs(SERVO_OUT_CAM0_TILT, 1500);
    ServoOut_SetPulseUs(SERVO_OUT_CAM1_PAN, 1500);
    ServoOut_SetPulseUs(SERVO_OUT_CAM1_TILT, 1500);
    ServoOut_SetPulseUs(SERVO_OUT_CAM2_PAN, 1800);
    CHECK(s_us[1] && !s_us[2] && !s_us[3] && !s_us[4] && s_us[5], "首帧只启动一根跟踪轴");
    poll_ms(19);
    ServoOut_SetPulseUs(SERVO_OUT_CAM0_TILT, 1600);
    CHECK(!s_us[2] && ServoOut_Pending(SERVO_OUT_CAM0_TILT), "不足一帧保持排队");
    poll_ms(1);
    CHECK_NEAR(s_us[2], 1600, 6, "最新脉宽生效");
    poll_ms(40);
    CHECK(s_us[3] && s_us[4] && !ServoOut_Pending(SERVO_OUT_CAM1_TILT), "四轴均完成写入");
    ServoOut_SetPulseUs(SERVO_OUT_CAM0_PAN, 1900);
    ServoOut_SetPulseUs(SERVO_OUT_CAM0_PAN, 1500);
    CHECK(!ServoOut_Pending(SERVO_OUT_CAM0_PAN), "撤销未发动作");
    ServoOut_SetPulseUs(SERVO_OUT_CAM1_PAN, 1550);
    poll_ms(9);
    CHECK(ServoOut_Pending(SERVO_OUT_CAM1_PAN), "短停恢复间隔未满");
    poll_ms(1);
    CHECK_NEAR(s_us[3], 1550, 6, "短停恢复间隔为半帧");
    poll_ms(20);
    s_fail = 1;
    ServoOut_SetPulseUs(SERVO_OUT_CAM1_TILT, 1700);
    CHECK(!ServoOut_Ready() && ServoOut_Pending(SERVO_OUT_CAM1_TILT), "总线异常保留请求");
    s_fail = 0;
    poll_ms(100);
    CHECK_NEAR(s_us[4], 1700, 6, "驱动重新初始化后按队列补发");

    poll_ms(60);
    ServoOut_BeginTracking();
    ServoOut_SetPulseUs(SERVO_OUT_CAM0_PAN, 1600);
    ServoOut_SetPulseUs(SERVO_OUT_CAM1_PAN, 1555);
    ServoOut_EndTracking(SERVO_OUT_CAM1_PAN);
    CHECK(!ServoOut_Pending(SERVO_OUT_CAM1_PAN) && ServoOut_Pending(SERVO_OUT_CAM0_PAN),
          "同轮接力优先写接手板水平轴");
    poll_ms(4);
    CHECK(ServoOut_Pending(SERVO_OUT_CAM0_PAN), "微调后仍须错峰");
    poll_ms(1);
    CHECK_NEAR(s_us[1], 1600, 6, "微调后四分之一帧放行");
    ServoOut_SetPulseUs(SERVO_OUT_CAM0_TILT, 1800);
    poll_ms(19);
    CHECK(ServoOut_Pending(SERVO_OUT_CAM0_TILT), "大幅转动后冷启动仍等待整帧");
    poll_ms(1);
    CHECK_NEAR(s_us[2], 1800, 6, "冷启动按时执行");

    TEST_REPORT("pca9685");
}
