/* test_main.c — 표준입력의 ADC 5개씩을 읽어 듀티를 출력 (PC에서 검증용) */
#include <stdio.h>
#include "line_follower.h"
int main(void) {
    lf_state_t st; lf_init(&st); unsigned a[5]; uint16_t adc[5]; int16_t dl, dr; int32_t e;
    while (scanf("%u %u %u %u %u", &a[0], &a[1], &a[2], &a[3], &a[4]) == 5) {
        for (int i = 0; i < 5; i++) adc[i] = (uint16_t)a[i];
        lf_step(&st, adc, &dl, &dr, &e);
        printf("%d %d %ld\n", dl, dr, (long)e);
    }
    return 0;
}
