/*
 * 模拟的 PCA9685：电脑端测试和 3D 仿真代替 pca9685_bus.c。
 * 按数据手册保存寄存器，把每路输出的脉宽交给 stub_pca_output（由使用方实现）。
 * stub_pca_bus_ok 返回 0 时总线报错，用来模拟 I2C 断线；stub_pca_power_cycle 模拟驱动板掉电重上电。
 */
#include "pca9685.h"
#include <string.h>

void stub_pca_output(int ch, uint32_t us);   /* us = 0 表示没有脉冲 */
int  stub_pca_bus_ok(void);

static uint8_t s_reg[256];
int stub_pca_writes;

static void PowerOnReset(void)
{
    memset(s_reg, 0, sizeof(s_reg));
    s_reg[PCA9685_REG_MODE1] = 0x11U;      /* 上电默认：睡眠 + ALLCALL */
    s_reg[PCA9685_REG_MODE2] = 0x04U;
    s_reg[PCA9685_REG_PRESCALE] = 0x1EU;
    for (int ch = 0; ch < 16; ch++) s_reg[PCA9685_REG_LED0_ON_L + 4 * ch + 3] = 0x10U;
}

static uint32_t ChannelUs(int ch)
{
    const uint8_t *r = &s_reg[PCA9685_REG_LED0_ON_L + 4 * ch];
    if ((s_reg[PCA9685_REG_MODE1] & PCA9685_MODE1_SLEEP) || (r[3] & 0x10U)) return 0;
    uint32_t on = (uint32_t)(r[0] | ((r[1] & 0x0FU) << 8)), off = (uint32_t)(r[2] | ((r[3] & 0x0FU) << 8));
    uint32_t width = (off + 4096U - on) & 0x0FFFU;
    double period_us = (s_reg[PCA9685_REG_PRESCALE] + 1.0) * 4096.0 * 1e6 / (double)PCA9685_OSC_HZ;
    return (uint32_t)(width * period_us / 4096.0 + 0.5);
}

static uint8_t s_powered = 0U;
void stub_pca_power_cycle(void) { PowerOnReset(); s_powered = 1U; }

int Pca9685_BusInit(void)
{
    if (!s_powered) stub_pca_power_cycle();
    return stub_pca_bus_ok() ? 0 : -1;
}

int Pca9685_BusWrite(uint8_t reg, const uint8_t *data, uint16_t len)
{
    if (!stub_pca_bus_ok()) return -1;
    stub_pca_writes++;
    uint8_t was_sleep = s_reg[PCA9685_REG_MODE1] & PCA9685_MODE1_SLEEP;
    for (uint16_t i = 0; i < len; i++) {
        uint8_t r = (uint8_t)(reg + ((s_reg[PCA9685_REG_MODE1] & PCA9685_MODE1_AI) ? i : 0));
        if (r == PCA9685_REG_PRESCALE && !(s_reg[PCA9685_REG_MODE1] & PCA9685_MODE1_SLEEP)) continue;   /* 不睡眠时写分频无效 */
        if (r >= 0xFAU && r <= 0xFDU) {      /* ALL_LED 写到每一路 */
            for (int ch = 0; ch < 16; ch++) s_reg[PCA9685_REG_LED0_ON_L + 4 * ch + (r - 0xFAU)] = data[i];
        }
        s_reg[r] = data[i];
    }
    uint8_t sleep_now = s_reg[PCA9685_REG_MODE1] & PCA9685_MODE1_SLEEP;
    if (reg >= PCA9685_REG_LED0_ON_L && reg < PCA9685_REG_LED0_ON_L + 64U) {
        int ch = (reg - PCA9685_REG_LED0_ON_L) / 4;
        stub_pca_output(ch, ChannelUs(ch));
    } else if (was_sleep != sleep_now || reg >= 0xFAU) {
        for (int ch = 0; ch < 16; ch++) stub_pca_output(ch, ChannelUs(ch));
    }
    return 0;
}

int Pca9685_BusRead(uint8_t reg, uint8_t *data, uint16_t len)
{
    if (!stub_pca_bus_ok()) return -1;
    for (uint16_t i = 0; i < len; i++) data[i] = s_reg[(uint8_t)(reg + i)];
    return 0;
}

uint8_t stub_pca_reg(uint8_t reg) { return s_reg[reg]; }
