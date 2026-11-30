/* line_follower.c — 12장에서 생성. 7장 센서 보정 + 8장 PID(kp=25.0, kd=0.25, v0=0.9) */
#include "line_follower.h"
static const int32_t LO[5] = {76, 27, 0, 49, 94};
static const int32_t SCALE_Q8[5] = {291, 263, 268, 269, 309};
static const int32_t Y[5] = {240, 120, 0, -120, -240};          /* 센서 위치, 0.1 mm */
#define TH 102
#define SUM_MIN 153
#define LOST_E 300
#define KP_Q8 640
#define KD_Q8 640
#define V0 900
static int32_t clamp(int32_t x, int32_t lo, int32_t hi) { return x < lo ? lo : (x > hi ? hi : x); }
void lf_init(lf_state_t *st) { st->prev = 0; st->last = 0; }
void lf_step(lf_state_t *st, const uint16_t adc[5], int16_t *duty_l, int16_t *duty_r, int32_t *e_out) {
    int32_t w[5], S = 0, num = 0, e, u;
    for (int i = 0; i < 5; i++) {
        int32_t c = clamp(((int32_t)adc[i] - LO[i]) * SCALE_Q8[i] / 256, 0, 1023);  /* 센서 보정 */
        w[i] = c > TH ? c - TH : 0;
        S += w[i]; num += w[i] * Y[i];
    }
    if (S < SUM_MIN) e = st->last > 0 ? LOST_E : (st->last < 0 ? -LOST_E : 0);  /* 선 놓침 */
    else e = num / S;                                                            /* 가중 평균 */
    u = (KP_Q8 * e + KD_Q8 * (e - st->prev)) / 256;                              /* PD */
    st->prev = st->last = e;
    *duty_l = (int16_t)clamp(V0 - u, -1000, 1000);
    *duty_r = (int16_t)clamp(V0 + u, -1000, 1000);
    *e_out = e;
}
