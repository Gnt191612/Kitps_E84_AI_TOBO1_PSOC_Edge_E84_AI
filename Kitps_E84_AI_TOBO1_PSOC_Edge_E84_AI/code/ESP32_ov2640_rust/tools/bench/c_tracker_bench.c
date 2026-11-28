/*
 * C side of the C ↔ Rust tracker benchmark.
 *
 * Build against the original ESP32 C sources and run once; it writes
 * /tmp/esp32_frames_weak.bin and /tmp/rgb565_rand.bin for
 * `tracker-core/examples/host_bench.rs`.
 *
 *   gcc -std=c11 -D_POSIX_C_SOURCE=200809L -O2 \
 *     -I$C_SRC -DEXP_TRACK_FULL_FRAME=0 -DTRACK_TIME_MS=bench_time_ms \
 *     tools/bench/c_tracker_bench.c \
 *     $C_SRC/tracking/tracker.c $C_SRC/tracking/closed_loop.c \
 *     $C_SRC/tracking/relock.c $C_SRC/algorithm/track_algorithm.c \
 *     $C_SRC/algorithm/filter.c $C_SRC/algorithm/predict.c \
 *     $C_SRC/Vision/roi/roi_select.c $C_SRC/Vision/feature.c \
 *     $C_SRC/Vision/preprocess.c -o /tmp/c_tracker_bench -lm
 */
#include "Vision/preprocess.h"
#include "tracking/tracker.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define W 160
#define H 120
#define FRAMES 90
#define REPEATS 400
#define GRAY_REPEATS 20000
#define FRAME_BYTES (W * H)
#define RGB_BYTES (FRAME_BYTES * 2)

static uint8_t g_bg[W * H];
static uint8_t g_tex[120 * 120];
static uint32_t g_sim_ms = 1000;
static uint8_t g_frames[FRAMES][W * H];

uint32_t bench_time_ms(void) { return g_sim_ms; }
void Logger_Print(int level, const char *fmt, ...) { (void)level; (void)fmt; }

static uint8_t clamp8(int v) { return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v); }

static void make_background(int strong)
{
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int v;
            if (strong) {
                srand((unsigned)((x / 8) * 131 + (y / 8) * 977 + 7));
                v = 60 + rand() % 140;
            } else {
                v = (int)(110 + 20 * sinf(x / 9.0f) + 15 * cosf(y / 7.0f));
                srand((unsigned)(x * 7919 + y * 104729));
                v += rand() % 9 - 4;
            }
            g_bg[y * W + x] = clamp8(v);
        }

    srand(12345);
    memset(g_tex, 0, sizeof(g_tex));
    for (int by = 0; by < 20; by++)
        for (int bx = 0; bx < 20; bx++) {
            int v = rand() % 256;
            for (int y = 0; y < 6; y++)
                for (int x = 0; x < 6; x++)
                    g_tex[(by * 6 + y) * 120 + bx * 6 + x] = (uint8_t)v;
        }
}

static void render(uint8_t *f, float cx, float cy, int tw, int th, int visible, unsigned seed)
{
    g_sim_ms += 33;
    memcpy(f, g_bg, sizeof(g_bg));
    if (visible) {
        int x0 = (int)lroundf(cx) - tw / 2;
        int y0 = (int)lroundf(cy) - th / 2;
        for (int y = 0; y < th; y++)
            for (int x = 0; x < tw; x++) {
                int px = x0 + x, py = y0 + y;
                if (px < 0 || py < 0 || px >= W || py >= H) continue;
                f[py * W + px] = g_tex[(y % 120) * 120 + (x % 120)];
            }
    }
    srand(seed);
    for (int i = 0; i < W * H; i++) f[i] = clamp8(f[i] + rand() % 7 - 3);
}

static double now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e6 + (double)ts.tv_nsec / 1e3;
}

int main(void)
{
    make_background(0);
    float cx = 80.0f, cy = 60.0f;
    for (int i = 0; i < FRAMES; i++) {
        float v = (i < 30) ? 1.5f : (i < 60) ? -1.5f : 1.0f;
        cx += v;
        cy += (i % 20 < 10) ? 0.3f : -0.3f;
        render(g_frames[i], cx, cy, 36, 80, 1, (unsigned)i);
    }

    FILE *file = fopen("/tmp/esp32_frames_weak.bin", "wb");
    if (!file) return 2;
    fwrite(g_frames, 1, sizeof(g_frames), file);
    fclose(file);

    uint32_t checksum = 0;
    for (size_t i = 0; i < sizeof(g_frames); i++)
        checksum = checksum * 131u + ((uint8_t *)g_frames)[i];

    static Tracker_t tracker;
    Tracker_Init(&tracker, 1, W, H);

    // Diagnostic run: verify the benchmark frames stay trackable.
    g_sim_ms = 1000;
    Tracker_StartAt(&tracker, 80, 60, 0);
    int lost = 0;
    int states[4] = {0, 0, 0, 0};
    for (int i = 0; i < FRAMES; i++) {
        g_sim_ms += 33;
        TrackState_t state = Tracker_Process(&tracker, 1, g_frames[i]);
        states[state]++;
        if (tracker.lost_flag) lost++;
    }
    printf("c_diag states=%d/%d/%d/%d lost=%d x=%.2f y=%.2f\n",
           states[0], states[1], states[2], states[3], lost,
           tracker.result_x_mm / 1.875f, tracker.result_y_mm / 1.875f);

    // Warm-up.
    g_sim_ms = 1000;
    Tracker_StartAt(&tracker, 80, 60, 0);
    for (int i = 0; i < FRAMES; i++) {
        g_sim_ms += 33;
        Tracker_Process(&tracker, 1, g_frames[i]);
    }

    double total = 0.0, first = 0.0, steady = 0.0;
    for (int r = 0; r < REPEATS; r++) {
        g_sim_ms = 1000;
        Tracker_StartAt(&tracker, 80, 60, 0);
        for (int i = 0; i < FRAMES; i++) {
            g_sim_ms += 33;
            double start = now_us();
            Tracker_Process(&tracker, 1, g_frames[i]);
            double elapsed = now_us() - start;
            total += elapsed;
            if (i == 0) first += elapsed;
            else steady += elapsed;
        }
    }

    double calls = (double)REPEATS * FRAMES;
    double steady_calls = (double)REPEATS * (FRAMES - 1);
    printf("c_checksum=%u frames=%d repeats=%d\n", checksum, FRAMES, REPEATS);
    printf("c_tracker_total_avg_us=%.3f c_tracker_first_us=%.3f c_tracker_steady_avg_us=%.3f\n",
           total / calls, first / REPEATS, steady / steady_calls);

    // Grayscale conversion benchmark, same input as the Rust example.
    static uint8_t rgb[RGB_BYTES];
    static uint8_t gray[FRAME_BYTES];
    uint32_t rng = 0x12345678;
    for (int i = 0; i < RGB_BYTES; i++) {
        rng = rng * 1664525u + 1013904223u;
        rgb[i] = (uint8_t)(rng >> 24);
    }
    file = fopen("/tmp/rgb565_rand.bin", "wb");
    if (!file) return 2;
    fwrite(rgb, 1, RGB_BYTES, file);
    fclose(file);

    for (int i = 0; i < 100; i++) Preprocess_ToGrayscale(rgb, gray, FRAME_BYTES);
    double gray_start = now_us();
    for (int i = 0; i < GRAY_REPEATS; i++) Preprocess_ToGrayscale(rgb, gray, FRAME_BYTES);
    double gray_us = (now_us() - gray_start) / GRAY_REPEATS;
    printf("c_gray_us=%.3f checksum=%u\n", gray_us,
           (unsigned)(gray[0] + gray[FRAME_BYTES - 1]));
    return 0;
}
