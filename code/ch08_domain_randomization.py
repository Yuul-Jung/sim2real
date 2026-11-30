# 8장 — 도메인 랜덤화(Domain Randomization): 한 대가 아니라 '여러 대의 로봇'에서 통하는 제어기
# %% CODE 01
# 무작위 로봇 뽑기: 가상 실기 값이 범위 안에 들어가는지 확인한다
from s2r_lib import *
import matplotlib.pyplot as plt
rng = np.random.default_rng(0)
real = virtual_real_params()
for k, (lo, hi) in DR_RANGES.items():
    v = getattr(real, k)
    print(f'{k:<15} 범위 [{lo:g}, {hi:g}]   가상 실기 {v:g}   {"안" if lo <= v <= hi else "밖!"}')
print('예: 뽑은 로봇 1대 →', {k: round(getattr(sample_params(rng), k), 4) for k in ['R', 'deadzone', 'v_batt', 'latency_steps']})
# %% CODE 02
# 기본 시뮬레이터에서 고른 제어기 두 개를 '무작위 로봇 30대'에 올려 본다
train_set = [sample_params(np.random.default_rng(100 + i)) for i in range(10)]    # 이득 고르기용
test_set = [sample_params(np.random.default_rng(500 + i)) for i in range(30)]     # 평가용 (따로 뽑음)

def evaluate(gain, robots, T=10.0, ctrl_cls=PID):
    logs = [run_episode(SimRobot(p, seed=i), ctrl_cls(**gain), T=T) for i, p in enumerate(robots)]
    prog = np.array([l['progress'] for l in logs]); lost = np.array([l['lost'] for l in logs])
    return prog, lost

for name, g in [('1장 PID', dict(kp=12, kd=0.5, v0=0.9)), ('4장 최고 PID', dict(kp=40, kd=0.0, v0=0.9))]:
    prog, lost = evaluate(g, test_set)
    print(f'{name:<10} {g}  성공률 {100 * (1 - lost.mean()):5.1f} %   평균 진행 {prog.mean():4.2f} m   최소 {prog.min():4.2f} m')
# %% CODE 03
# 이득 고르기: (가) 기본 로봇 1대에서 가장 빠른 것  vs  (나) 무작위 로봇 10대 모두 이탈 없이 평균이 가장 큰 것
grid = [dict(kp=kp, kd=kd, v0=v0) for kp in [10, 16, 25, 40] for kd in [0.0, 0.25, 0.5] for v0 in [0.6, 0.7, 0.8, 0.9]]
nominal_pick = max(grid, key=lambda g: (lambda l: -1 if l['lost'] else l['progress'])(run_episode(SimRobot(), PID(**g), T=10)))
table = []
for g in grid:
    prog, lost = evaluate(g, train_set)
    table.append((g, prog.mean(), lost.sum()))
ok = [r for r in table if r[2] == 0]
dr_pick = max(ok, key=lambda r: r[1])[0]
print('(가) 기본 로봇에서 고른 이득 :', nominal_pick)
print('(나) 무작위 로봇에서 고른 이득:', dr_pick)
print('이탈 없는 조합 수: %d / %d' % (len(ok), len(grid)))
# %% CODE 04
# 평가: 처음 보는 무작위 로봇 30대와 가상 실기(난수 5가지)
results = {}
for name, g in [('(가) 기본 로봇', nominal_pick), ('(나) 랜덤화', dr_pick)]:
    prog, lost = evaluate(g, test_set)
    rp, rl = evaluate(g, [virtual_real_params()] * 5)
    results[name] = prog
    print(f'{name:<10} 무작위 30대: 성공률 {100 * (1 - lost.mean()):5.1f} %, 평균 {prog.mean():4.2f} m  |  '
          f'가상 실기: 평균 {rp.mean():4.2f} m, 이탈 {rl.sum()}/5')
# %% CODE 05
fig, ax = plt.subplots(figsize=(6.8, 3.4))
bins = np.linspace(0, 6, 25)
ax.hist(results['(가) 기본 로봇'], bins=bins, alpha=0.6, color='#9AA0A8', label=f'(가) {nominal_pick}')
ax.hist(results['(나) 랜덤화'], bins=bins, alpha=0.7, color='#4635B1', label=f'(나) {dr_pick}')
ax.set_xlabel('10초 진행 거리 [m] (왼쪽 끝 = 일찍 선 이탈)'); ax.set_ylabel('로봇 수')
ax.legend(fontsize=7.5); ax.grid(alpha=0.3); ax.set_title('처음 보는 무작위 로봇 30대에서의 결과')
plt.tight_layout(); plt.show()
