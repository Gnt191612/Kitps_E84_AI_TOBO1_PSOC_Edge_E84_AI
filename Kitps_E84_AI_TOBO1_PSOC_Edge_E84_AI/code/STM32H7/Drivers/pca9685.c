/**
 * @file    pca9685.c
 * @brief   PCA9685 寄存器配置与通道输出
 */

#include "pca9685.h"
#include "main.h"

static uint8_t s_prescale = 121U;

static uint8_t PrescaleFor(uint32_t hz)
{
    /* 数据手册：prescale = round(osc / (4096 × f)) − 1 */
    uint32_t div = (PCA9685_OSC_HZ + 2048UL * hz) / (4096UL * hz);
    if (div < 4U) div = 4U;
    if (div > 256U) div = 256U;
    return (uint8_t)(div - 1U);
}

uint32_t Pca9685_PeriodUs(void)
{
    return (uint32_t)(((uint64_t)(s_prescale + 1U) * 4096ULL * 1000000ULL) / PCA9685_OSC_HZ);
}

uint16_t Pca9685_UsToCount(uint32_t us)
{
    uint32_t period = Pca9685_PeriodUs();
    uint32_t c = (uint32_t)(((uint64_t)us * 4096ULL + period / 2U) / period);
    return (uint16_t)((c > 4095U) ? 4095U : c);
}

static int Write1(uint8_t reg, uint8_t v) { return Pca9685_BusWrite(reg, &v, 1U); }

int Pca9685_Init(void)
{
    if (Pca9685_BusInit() != 0) return -1;
    s_prescale = PrescaleFor(PCA9685_PWM_HZ);
    /* 改分频必须在睡眠时；先关掉全部输出，舵机在第一次设定角度前不会乱动 */
    if (Write1(PCA9685_REG_MODE1, PCA9685_MODE1_SLEEP | PCA9685_MODE1_AI) != 0) return -1;
    if (Write1(PCA9685_REG_PRESCALE, s_prescale) != 0) return -1;
    if (Write1(PCA9685_REG_MODE2, PCA9685_MODE2_OUTDRV) != 0) return -1;
    if (Write1(PCA9685_REG_ALL_OFF_H, 0x10U) != 0) return -1;
    if (Write1(PCA9685_REG_MODE1, PCA9685_MODE1_AI) != 0) return -1;
    HAL_Delay(1U);   /* 振荡器起振需要 500 us */
    return 0;
}

int Pca9685_SetChannel(uint8_t ch, uint16_t on_count, uint16_t width_count)
{
    if (ch > 15U) return -1;
    on_count &= 0x0FFFU;
    if (width_count > 4095U) width_count = 4095U;
    uint16_t off = (uint16_t)((on_count + width_count) & 0x0FFFU);
    uint8_t b[4] = { (uint8_t)on_count, (uint8_t)(on_count >> 8),
                     (uint8_t)off, (uint8_t)(off >> 8) };    /* OFF_H 第 4 位清零：退出全关 */
    return Pca9685_BusWrite((uint8_t)(PCA9685_REG_LED0_ON_L + 4U * ch), b, 4U);
}

int Pca9685_CheckAwake(void)
{
    uint8_t m = 0;
    if (Pca9685_BusRead(PCA9685_REG_MODE1, &m, 1U) != 0) return -1;
    return (m & PCA9685_MODE1_SLEEP) ? 1 : 0;
}
