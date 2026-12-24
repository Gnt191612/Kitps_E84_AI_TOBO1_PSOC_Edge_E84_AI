/* 仿真专用：灰度帧由宿主写入，每台相机独占一个实例。 */
#include "algorithm/track_algorithm.h"
static uint8_t frame[160 * 120];
static TrackAlgo_t tracker;
static uint32_t clock_ms;
static float x, y;
uint32_t sim_time(void) { return clock_ms; }
#define EXPORT __attribute__((visibility("default")))
EXPORT uint8_t *pixels(void) { return frame; }
EXPORT void seed(int px, int py) {
    TrackAlgo_Init(&tracker);
    TrackAlgo_SetSeed(&tracker, px, py);
}
EXPORT int process(uint32_t ms, int radius) {
    clock_ms = ms;
    if (!TrackAlgo_Process(&tracker, frame, 160, 120, &x, &y)) return 1;
    return radius && !TrackAlgo_Reacquire(&tracker, frame, 160, 120, -1, -1, radius, &x, &y);
}
EXPORT float px(void) { return x / 1.875f; }
EXPORT float py(void) { return y / 1.875f; }
