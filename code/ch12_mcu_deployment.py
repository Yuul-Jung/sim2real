# 12장 — MCU 배포와 실기 절차: 고정소수점 제어기, C 코드 생성·검증, 실기 기록 비교 도구
# %% CODE 01
# 실기에 올릴 제어기 = 7장 센서 보정 + 8장 랜덤화로 고른 PID(kp=25, kd=0.25, v0=0.9).
# MCU에는 부동소수점이 없거나 느린 경우가 많으므로, 모든 계산을 정수로 바꾼다.
from s2r_lib import *
import subprocess, os, csv

LO = np.array([0.074, 0.026, 0.0, 0.048, 0.092])     # 7장 CODE 04: 채널별 흰 바닥 값
HI = np.array([0.955, 1.0, 0.956, 1.0, 0.921])        # 7장 CODE 04: 채널별 검은 선 값
GAIN = dict(kp=25.0, kd=0.25, v0=0.9)                  # 8장 CODE 03 (나)

def cdiv(a, b):
    """C 언어의 정수 나눗셈(0 쪽으로 버림)을 파이썬에서 똑같이"""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b > 0) else -q

# 정수 상수: ADC 0~1023, 선 위치 0.1 mm 단위, 듀티 0.1 % 단위(−1000~1000), 이득은 Q8(×256)
C = dict(
    LO=[int(round(v * 1023)) for v in LO],
    SCALE_Q8=[int(round(1023 * 256 / ((h - l) * 1023))) for l, h in zip(LO, HI)],
    Y=[240, 120, 0, -120, -240],                       # SENSOR_Y [m] × 10000
    TH=102, SUM_MIN=153, LOST_E=300,                   # 0.1 × 1023, 0.15 × 1023, 30 mm
    KP_Q8=int(round(GAIN['kp'] * 0.1 * 256)),          # duty‰ = kp × 0.1 × e[0.1mm]
    KD_Q8=int(round(GAIN['kd'] * 10 * 256)),           # duty‰ = kd × 10 × Δe[0.1mm]  (Δt = 10 ms)
    V0=int(round(GAIN['v0'] * 1000)))
for k, v in C.items():
    print(f'{k:<9} = {v}')
# %% CODE 02
# 같은 계산을 두 가지로: 부동소수점(기준) / 정수(MCU용). 정수판은 C 코드와 한 줄씩 대응하도록 쓴다.
class FloatCtrl(PID):
    def __call__(self, sensors):
        return super().__call__(np.clip((sensors - LO) / (HI - LO), 0, 1))

class FixedCtrl:
    def __init__(self):
        self.prev = 0; self.last = 0
    def __call__(self, sensors):
        adc = [int(round(v * 1023)) for v in sensors]                     # 실기에서는 ADC 값 그대로
        c = [min(max(cdiv((a - lo) * s, 256), 0), 1023) for a, lo, s in zip(adc, C['LO'], C['SCALE_Q8'])]
        w = [max(x - C['TH'], 0) for x in c]
        S = sum(w)
        if S < C['SUM_MIN']:
            e = C['LOST_E'] if self.last > 0 else (-C['LOST_E'] if self.last < 0 else 0)
        else:
            e = cdiv(sum(wi * yi for wi, yi in zip(w, C['Y'])), S)
        u = cdiv(C['KP_Q8'] * e + C['KD_Q8'] * (e - self.prev), 256)
        self.prev = self.last = e
        dl = min(max(C['V0'] - u, -1000), 1000); dr = min(max(C['V0'] + u, -1000), 1000)
        self.out = (adc, dl, dr, e)
        return dl / 1000, dr / 1000

# 가상 실기를 부동소수점 제어기로 달리며 센서 값을 기록 → 같은 입력을 두 제어기에 넣어 출력 비교
robot = VirtualRealRobot(seed=31); robot.reset(); ref = FloatCtrl(**GAIN); stream = []
for _ in range(600):
    s, _, _ = robot.read(); stream.append(s); robot.step(*ref(s))
f_ctrl, x_ctrl = FloatCtrl(**GAIN), FixedCtrl()
diff = [np.abs(np.clip(np.array(f_ctrl(s)), -1, 1) - np.array(x_ctrl(s))).max() for s in stream]
print('기록 %d주기, 듀티 차이 최대 %.4f, 평균 %.5f (듀티 1.0 = 100 %%)' % (len(stream), max(diff), np.mean(diff)))
# %% CODE 03
# 닫힌 루프 비교: 가상 실기에서 부동소수점 제어기와 정수 제어기를 같은 조건(난수 5가지)으로
for name, make in [('부동소수점', lambda: FloatCtrl(**GAIN)), ('정수(MCU용)', lambda: FixedCtrl())]:
    logs = [run_episode(VirtualRealRobot(seed=40 + s), make(), T=12) for s in range(5)]
    print(f'{name:<10} 진행 평균 {np.mean([l["progress"] for l in logs]):4.2f} m, '
          f'평균 오차 {np.mean([l["mae_mm"] for l in logs]):4.1f} mm, 이탈 {sum(l["lost"] for l in logs)}/5')
# %% CODE 04
# C 코드 생성 → gcc로 빌드 → 기록한 센서 입력을 넣어 파이썬 정수판과 '비트 단위로' 같은지 확인
os.makedirs('firmware', exist_ok=True)
arr = lambda v: '{' + ', '.join(str(x) for x in v) + '}'
header = f"""/* line_follower.h — 12장에서 생성 (s2r 교재). 고정소수점 라인트레이서 제어기 */
#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H
#include <stdint.h>
typedef struct {{ int32_t prev; int32_t last; }} lf_state_t;
void lf_init(lf_state_t *st);
/* adc[5]: 센서 ADC 값(0~1023, 왼쪽부터), duty: 0.1 % 단위(-1000~1000). 10 ms마다 한 번 부른다. */
void lf_step(lf_state_t *st, const uint16_t adc[5], int16_t *duty_l, int16_t *duty_r, int32_t *e_out);
#endif
"""
source = f"""/* line_follower.c — 12장에서 생성. 7장 센서 보정 + 8장 PID(kp={GAIN['kp']}, kd={GAIN['kd']}, v0={GAIN['v0']}) */
#include "line_follower.h"
static const int32_t LO[5] = {arr(C['LO'])};
static const int32_t SCALE_Q8[5] = {arr(C['SCALE_Q8'])};
static const int32_t Y[5] = {arr(C['Y'])};          /* 센서 위치, 0.1 mm */
#define TH {C['TH']}
#define SUM_MIN {C['SUM_MIN']}
#define LOST_E {C['LOST_E']}
#define KP_Q8 {C['KP_Q8']}
#define KD_Q8 {C['KD_Q8']}
#define V0 {C['V0']}
static int32_t clamp(int32_t x, int32_t lo, int32_t hi) {{ return x < lo ? lo : (x > hi ? hi : x); }}
void lf_init(lf_state_t *st) {{ st->prev = 0; st->last = 0; }}
void lf_step(lf_state_t *st, const uint16_t adc[5], int16_t *duty_l, int16_t *duty_r, int32_t *e_out) {{
    int32_t w[5], S = 0, num = 0, e, u;
    for (int i = 0; i < 5; i++) {{
        int32_t c = clamp(((int32_t)adc[i] - LO[i]) * SCALE_Q8[i] / 256, 0, 1023);  /* 센서 보정 */
        w[i] = c > TH ? c - TH : 0;
        S += w[i]; num += w[i] * Y[i];
    }}
    if (S < SUM_MIN) e = st->last > 0 ? LOST_E : (st->last < 0 ? -LOST_E : 0);  /* 선 놓침 */
    else e = num / S;                                                            /* 가중 평균 */
    u = (KP_Q8 * e + KD_Q8 * (e - st->prev)) / 256;                              /* PD */
    st->prev = st->last = e;
    *duty_l = (int16_t)clamp(V0 - u, -1000, 1000);
    *duty_r = (int16_t)clamp(V0 + u, -1000, 1000);
    *e_out = e;
}}
"""
test_main = """/* test_main.c — 표준입력의 ADC 5개씩을 읽어 듀티를 출력 (PC에서 검증용) */
#include <stdio.h>
#include "line_follower.h"
int main(void) {
    lf_state_t st; lf_init(&st); unsigned a[5]; uint16_t adc[5]; int16_t dl, dr; int32_t e;
    while (scanf("%u %u %u %u %u", &a[0], &a[1], &a[2], &a[3], &a[4]) == 5) {
        for (int i = 0; i < 5; i++) adc[i] = (uint16_t)a[i];
        lf_step(&st, adc, &dl, &dr, &e);
        printf("%d %d %ld\\n", dl, dr, (long)e);
    }
    return 0;
}
"""
for name, text in [('line_follower.h', header), ('line_follower.c', source), ('test_main.c', test_main)]:
    open(f'firmware/{name}', 'w').write(text)
build = subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-O2', '-o', 'firmware/lf_test',
                        'firmware/line_follower.c', 'firmware/test_main.c'], capture_output=True, text=True)
print('gcc 빌드:', '성공' if build.returncode == 0 else '실패', '/ 경고', build.stderr.count('warning'), '개')
inp = '\n'.join(' '.join(str(int(round(v * 1023))) for v in s) for s in stream)
c_out = [tuple(map(int, line.split())) for line in
         subprocess.run(['firmware/lf_test'], input=inp, capture_output=True, text=True).stdout.split('\n') if line]
py = FixedCtrl(); py_out = []
for s in stream:
    py(s); py_out.append((py.out[1], py.out[2], py.out[3]))
same = sum(a == b for a, b in zip(c_out, py_out))
print(f'C 출력 {len(c_out)}줄 중 파이썬 정수판과 완전히 같은 줄: {same}')
# %% CODE 05
# 실기 기록 형식과 '재생(replay) 비교' 도구: 기록한 듀티 명령을 시뮬레이터에 다시 넣어 엔코더를 비교한다.
# 실제 로봇의 CSV도 같은 열 이름으로 저장하면 이 함수를 그대로 쓸 수 있다.
os.makedirs('logs', exist_ok=True)
def record_run(robot, ctrl, path, T=6.0):
    robot.reset(); rows = []
    for k in range(int(T / DT_CTRL)):
        s, _, _ = robot.read(); ul, ur = ctrl(s); robot.step(ul, ur); el, er = robot.encoder()
        rows.append([k * 10, *[int(round(v * 1023)) for v in s], int(round(ul * 1000)), int(round(ur * 1000)), el, er])
    with open(path, 'w', newline='') as f:
        wr = csv.writer(f); wr.writerow(['t_ms', 'adc0', 'adc1', 'adc2', 'adc3', 'adc4', 'duty_l', 'duty_r', 'enc_l', 'enc_r'])
        wr.writerows(rows)
    return path

def replay_gap(path, params):
    """CSV의 듀티 명령을 시뮬레이터에 그대로 넣고, 엔코더 틱 차이를 돌려준다(열린 루프 재생)"""
    data = np.loadtxt(path, delimiter=',', skiprows=1)
    sim = SimRobot(params); sim.reset(); ticks = []
    for row in data:
        sim.step(np.clip(row[6] / 1000, -1, 1), np.clip(row[7] / 1000, -1, 1)); ticks.append(sim.encoder())
    ticks = np.array(ticks); real = data[:, 8:10]
    return np.abs(ticks - real).max(axis=0), data.shape[0]

path = record_run(VirtualRealRobot(seed=50), FixedCtrl(), 'logs/vreal_run_example.csv')
ident = replace(NOMINAL, v_batt=7.2, body_mass=0.31, wheel_radius=0.0192, R=12.45, damping=5.988e-4,
                deadzone=0.7113, gain_r=0.9304, latency_steps=3)                      # 7장 식별 결과
for name, p in [('기본 시뮬레이터', NOMINAL), ('식별한 시뮬레이터', ident)]:
    err, n = replay_gap(path, p)
    print(f'{name:<10} 재생 {n}주기(6초) 뒤 엔코더 틱 차이 최대: 왼쪽 {err[0]:4.0f}, 오른쪽 {err[1]:4.0f} 틱 (360틱 = 1바퀴)')
print('기록 파일:', path, '/ 앞 3줄:')
print(''.join(open(path).readlines()[:4]), end='')
