/**
 * @file    pca9685_bus.c
 * @brief   PCA9685 的 I2C1 总线（只在板上编译；电脑端测试和仿真用 tests/stubs/pca9685_fake.c）
 *
 * PB8 = I2C1_SCL，PB9 = I2C1_SDA（AF4，开漏）。上拉用驱动板自带的 10 kΩ（接在模块 VCC = 3.3 V）。
 * 板载上拉较弱、杜邦线又长，所以跑 100 kHz；写一路通道约 0.6 ms。
 */

#include "pca9685.h"
#include "main.h"

static I2C_HandleTypeDef s_i2c;
static uint8_t s_bus_ok = 0U;

/* RM0433 表：I2CCLK 4 MHz 时 100 kHz 的参数是 SCLL 0x13、SCLH 0x0F、SDADEL 2、SCLDEL 4。
 * 按实际内核时钟换算分频；分频到顶仍偏快时把高低电平时间一起放大 */
static uint32_t Timing100k(uint32_t clk)
{
    uint32_t presc = (clk + 3999999UL) / 4000000UL;
    uint32_t k = 1U;
    if (presc > 16U) { k = (presc + 15U) / 16U; presc = 16U; }
    if (presc == 0U) presc = 1U;
    uint32_t scll = 0x13U * k, sclh = 0x0FU * k;
    if (scll > 255U) scll = 255U;
    if (sclh > 255U) sclh = 255U;
    return ((presc - 1U) << 28) | (4U << 20) | (2U << 16) | (sclh << 8) | scll;
}

int Pca9685_BusInit(void)
{
    if (s_bus_ok) return 0;
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &g);

    s_i2c.Instance = I2C1;
    /* I2C123 内核时钟复位后默认取 PCLK1，本工程没有改它 */
    s_i2c.Init.Timing = Timing100k(HAL_RCC_GetPCLK1Freq());
    s_i2c.Init.OwnAddress1 = 0;
    s_i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    s_i2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    s_i2c.Init.OwnAddress2 = 0;
    s_i2c.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    s_i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    s_i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&s_i2c) != HAL_OK) return -1;
    HAL_I2CEx_ConfigAnalogFilter(&s_i2c, I2C_ANALOGFILTER_ENABLE);
    s_bus_ok = 1U;
    return 0;
}

int Pca9685_BusWrite(uint8_t reg, const uint8_t *data, uint16_t len)
{
    if (HAL_I2C_Mem_Write(&s_i2c, (uint16_t)(PCA9685_ADDR << 1), reg, I2C_MEMADD_SIZE_8BIT,
                          (uint8_t *)data, len, 5U) == HAL_OK) return 0;
    /* 总线卡住时重新初始化外设，下一次再试 */
    HAL_I2C_DeInit(&s_i2c);
    s_bus_ok = 0U;
    return -1;
}

int Pca9685_BusRead(uint8_t reg, uint8_t *data, uint16_t len)
{
    if (HAL_I2C_Mem_Read(&s_i2c, (uint16_t)(PCA9685_ADDR << 1), reg, I2C_MEMADD_SIZE_8BIT,
                         data, len, 5U) == HAL_OK) return 0;
    HAL_I2C_DeInit(&s_i2c);
    s_bus_ok = 0U;
    return -1;
}
