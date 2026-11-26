/**
 * @file    pca9685.h
 * @brief   PCA9685 16 路 PWM 舵机驱动板（I2C1：PB8 SCL / PB9 SDA，地址 0x40）
 *
 * 芯片内部振荡器标称 25 MHz，实际常有几个百分点的偏差，脉宽会跟着偏。
 * 上板后用示波器量一路 1500 us 的实际脉宽，按比例改 PCA9685_OSC_HZ。
 *
 * 总线读写分成 Pca9685_Bus*：板上用 pca9685_bus.c（HAL I2C），
 * 电脑端测试和 3D 仿真用 tests/stubs/pca9685_fake.c（模拟芯片寄存器）。
 */
#ifndef __PCA9685_H
#define __PCA9685_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PCA9685_ADDR        0x40U        /* A0~A5 焊盘都不短接 */
#ifndef PCA9685_OSC_HZ
#define PCA9685_OSC_HZ      25000000UL   /* 内部振荡器，上板校准 */
#endif
#define PCA9685_PWM_HZ      50U
#define PCA9685_STAGGER     512U         /* 各通道脉冲起点错开 2.5 ms，不同时出现上升沿 */

#define PCA9685_REG_MODE1       0x00U
#define PCA9685_REG_MODE2       0x01U
#define PCA9685_REG_LED0_ON_L   0x06U
#define PCA9685_REG_ALL_OFF_H   0xFDU
#define PCA9685_REG_PRESCALE    0xFEU
#define PCA9685_MODE1_RESTART   0x80U
#define PCA9685_MODE1_AI        0x20U    /* 寄存器地址自动递增 */
#define PCA9685_MODE1_SLEEP     0x10U
#define PCA9685_MODE2_OUTDRV    0x04U    /* 推挽输出 */

/* 返回 0 = 成功 */
int      Pca9685_Init(void);
int      Pca9685_SetChannel(uint8_t ch, uint16_t on_count, uint16_t width_count);
/* 0 = 正常工作；1 = 芯片复位过（掉电后处于睡眠），要重新初始化；-1 = 总线错误 */
int      Pca9685_CheckAwake(void);
uint16_t Pca9685_UsToCount(uint32_t us);
uint32_t Pca9685_PeriodUs(void);

/* 总线层 */
int Pca9685_BusInit(void);
int Pca9685_BusWrite(uint8_t reg, const uint8_t *data, uint16_t len);
int Pca9685_BusRead(uint8_t reg, uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* __PCA9685_H */
