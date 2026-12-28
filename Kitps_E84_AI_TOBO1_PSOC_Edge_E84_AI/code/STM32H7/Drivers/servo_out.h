/**
 * @file    servo_out.h
 * @brief   7 路舵机脉宽输出：经 PCA9685 驱动板（默认），或 H7 定时器直接输出（SERVO_OUT_PCA9685=0）
 *
 * PCA9685 通道号就是下面的枚举值，舵机插头按这个顺序插（见 WIRING.md）。
 */
#ifndef __SERVO_OUT_H
#define __SERVO_OUT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SERVO_OUT_PCA9685
#define SERVO_OUT_PCA9685   1
#endif

typedef enum {
    SERVO_OUT_RADAR = 0,     /* 雷达水平 */
    SERVO_OUT_CAM0_PAN,      /* ESP32-A 水平 */
    SERVO_OUT_CAM0_TILT,     /* ESP32-A 俯仰 */
    SERVO_OUT_CAM1_PAN,      /* ESP32-B 水平 */
    SERVO_OUT_CAM1_TILT,     /* ESP32-B 俯仰 */
    SERVO_OUT_CAM2_PAN,      /* 84E 水平 */
    SERVO_OUT_CAM2_TILT,     /* 84E 俯仰 */
    SERVO_OUT_COUNT
} ServoOutCh_t;

void     ServoOut_Init(void);
/* 仅在初始化前选择试验策略。实机没有电流或轴位置反馈。 */
void     ServoOut_SetGuard(uint8_t enabled);
uint8_t  ServoOut_Pending(ServoOutCh_t ch);
/* 一次跟踪回调内先收集修正，再优先写入新接手板的水平轴。 */
void     ServoOut_BeginTracking(void);
void     ServoOut_EndTracking(ServoOutCh_t priority);
/* 记下目标脉宽并尽快输出；写入失败时由 ServoOut_Poll 重试 */
void     ServoOut_SetPulseUs(ServoOutCh_t ch, uint32_t us);
/* 每轮主循环调用：重试失败的通道，驱动板掉电复位后重新初始化 */
void     ServoOut_Poll(void);
uint8_t  ServoOut_Ready(void);
uint32_t ServoOut_ErrorCount(void);

#ifdef __cplusplus
}
#endif

#endif /* __SERVO_OUT_H */
