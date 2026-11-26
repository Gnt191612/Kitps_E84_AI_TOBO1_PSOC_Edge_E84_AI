/**
 * @file    servo_out.c
 * @brief   7 路舵机脉宽输出
 */

#include "servo_out.h"
#include "main.h"
#include "logger.h"

static uint8_t  s_init = 0U;
static uint8_t  s_ready = 0U;
static uint32_t s_errors = 0U;

#if SERVO_OUT_PCA9685
#include "pca9685.h"

#define POLL_MS         20U      /* 重试间隔 */
#define CHECK_MS        1000U    /* 多久确认一次驱动板没有掉电复位 */
#define LOG_MS          1000U

static uint32_t s_want_us[SERVO_OUT_COUNT];
static uint16_t s_sent[SERVO_OUT_COUNT];
static uint8_t  s_dirty = 0U;          /* 第 i 位 = 第 i 路还没写成功 */
static uint32_t s_last_poll, s_last_check, s_last_log, s_logged_errors;

static void Flush(uint8_t ch)
{
    uint16_t c = Pca9685_UsToCount(s_want_us[ch]);
    if (!s_ready) { s_dirty |= (uint8_t)(1U << ch); return; }
    if (Pca9685_SetChannel(ch, (uint16_t)(ch * PCA9685_STAGGER), c) == 0) {
        s_sent[ch] = c;
        s_dirty &= (uint8_t)~(1U << ch);
    } else {
        s_dirty |= (uint8_t)(1U << ch);
        s_errors++;
        s_ready = 0U;
    }
}

static void Start(void)
{
    s_ready = (Pca9685_Init() == 0) ? 1U : 0U;
    if (!s_ready) { s_errors++; return; }
    for (uint8_t i = 0; i < SERVO_OUT_COUNT; i++) {
        s_sent[i] = 0xFFFFU;
        if (s_want_us[i]) s_dirty |= (uint8_t)(1U << i);   /* 驱动板重新上电后补发全部角度 */
    }
}

void ServoOut_Init(void)
{
    if (s_init) return;
    s_init = 1U;
    Start();
    if (!s_ready) Logger_Print(LOG_ERROR, "PCA9685 not found on I2C1 (PB8/PB9, addr 0x40), retrying");
}

void ServoOut_SetPulseUs(ServoOutCh_t ch, uint32_t us)
{
    if (ch >= SERVO_OUT_COUNT) return;
    if (!s_init) ServoOut_Init();
    s_want_us[ch] = us;
    if (Pca9685_UsToCount(us) == s_sent[ch] && !(s_dirty & (1U << ch))) return;
    Flush((uint8_t)ch);
}

void ServoOut_Poll(void)
{
    if (!s_init) return;
    uint32_t now = HAL_GetTick();
    if ((now - s_last_poll) < POLL_MS) return;
    s_last_poll = now;

    if (s_ready && (now - s_last_check) >= CHECK_MS) {
        s_last_check = now;
        int awake = Pca9685_CheckAwake();
        if (awake != 0) {
            s_ready = 0U;
            if (awake < 0) s_errors++;
            else Logger_Print(LOG_WARN, "PCA9685 was reset (power loss?), reinitializing");
        }
    }
    if (!s_ready) Start();
    for (uint8_t i = 0; i < SERVO_OUT_COUNT && s_ready; i++) {
        if (s_dirty & (1U << i)) Flush(i);
    }
    if (s_errors != s_logged_errors && (now - s_last_log) >= LOG_MS) {
        s_last_log = now;
        s_logged_errors = s_errors;
        Logger_Print(LOG_WARN, "PCA9685 I2C errors=%lu, servos hold their last pulse", (unsigned long)s_errors);
    }
}

#else   /* H7 定时器直接输出 */
#include "tim.h"

static const struct { TIM_HandleTypeDef *htim; uint32_t channel; } s_tbl[SERVO_OUT_COUNT] = {
    { &htim2, TIM_CHANNEL_1 },   /* 雷达: PA0 */
    { &htim2, TIM_CHANNEL_2 },   /* CAM0 Pan: PA1 */
    { &htim2, TIM_CHANNEL_3 },   /* CAM0 Tilt: PA2 */
    { &htim2, TIM_CHANNEL_4 },   /* CAM1 Pan: PA3 */
    { &htim3, TIM_CHANNEL_2 },   /* CAM1 Tilt: PC7 */
    { &htim3, TIM_CHANNEL_3 },   /* CAM2 Pan: PB0 */
    { &htim3, TIM_CHANNEL_4 },   /* CAM2 Tilt: PB1 */
};
static uint8_t s_started = 0U;

void ServoOut_Init(void) { s_init = 1U; s_ready = 1U; }

void ServoOut_SetPulseUs(ServoOutCh_t ch, uint32_t us)
{
    if (ch >= SERVO_OUT_COUNT) return;
    /* 定时器 1 MHz 计数，比较值就是微秒；先装载脉宽再启动，避免上电输出旧值 */
    __HAL_TIM_SET_COMPARE(s_tbl[ch].htim, s_tbl[ch].channel, us);
    if (!(s_started & (1U << ch))) {
        HAL_TIM_PWM_Start(s_tbl[ch].htim, s_tbl[ch].channel);
        s_started |= (uint8_t)(1U << ch);
    }
}

void ServoOut_Poll(void) {}
#endif

uint8_t  ServoOut_Ready(void) { return s_ready; }
uint32_t ServoOut_ErrorCount(void) { return s_errors; }
