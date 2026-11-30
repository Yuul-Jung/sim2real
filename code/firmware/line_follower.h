/* line_follower.h — 12장에서 생성 (s2r 교재). 고정소수점 라인트레이서 제어기 */
#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H
#include <stdint.h>
typedef struct { int32_t prev; int32_t last; } lf_state_t;
void lf_init(lf_state_t *st);
/* adc[5]: 센서 ADC 값(0~1023, 왼쪽부터), duty: 0.1 % 단위(-1000~1000). 10 ms마다 한 번 부른다. */
void lf_step(lf_state_t *st, const uint16_t adc[5], int16_t *duty_l, int16_t *duty_r, int32_t *e_out);
#endif
