# 10장 — 랜덤화로 학습한 정책의 전이: 시뮬레이터에서만 잘하는 정책 vs 어디서나 버티는 정책
# %% CODE 01
# 9장 정책(기본 로봇 1대에서 학습)을 가상 실기에 그대로 올린다 — 학습 정책의 '시뮬레이터 과적합'
from s2r_lib import *
import matplotlib.pyplot as plt
theta_nom = np.load('policies/policy_nominal.npy')

def batch(theta, robots, T=12.0):
    logs = [run_episode(SimRobot(p, seed=i), MLPPolicy(theta), T=T) for i, p in enumerate(robots)]
    return np.array([l['progress'] for l in logs]), np.array([l['lost'] for l in logs])

vreal_set = [virtual_real_params()] * 10                       # 같은 가상 실기, 센서 잡음 난수만 10가지
prog, lost = batch(theta_nom, [NOMINAL])
print('9장 정책 · 기본 시뮬레이터 : 진행 %.2f m, 이탈 %d/1' % (prog.mean(), lost.sum()))
prog, lost = batch(theta_nom, vreal_set)
print('9장 정책 · 가상 실기 10번  : 평균 진행 %.2f m, 이탈 %d/10' % (prog.mean(), lost.sum()))
# %% CODE 02
# 같은 방법(CEM, 30회차)으로 다시 학습하되, 회차마다 무작위 로봇 2대를 새로 뽑아 평가한다
import time
t0 = time.time()
dr_robots = lambda it: [sample_params(np.random.default_rng(1000 + 2 * it + j)) for j in range(2)]
theta_dr, hist_dr = cem(dr_robots, iters=30, seed=0)
np.save('policies/policy_dr.npy', theta_dr)
print('학습 시간 %.0f초, 저장: policies/policy_dr.npy' % (time.time() - t0))
# %% CODE 03
# 두 정책 + 8장 PID를 같은 시험대에 올린다: 기본 로봇, 처음 보는 무작위 로봇 30대, 가상 실기 10번
test_set = [sample_params(np.random.default_rng(500 + i)) for i in range(30)]   # 8장과 같은 평가용 로봇

def pid_batch(g, robots, T=12.0):
    logs = [run_episode(SimRobot(p, seed=i), PID(**g), T=T) for i, p in enumerate(robots)]
    return np.array([l['progress'] for l in logs]), np.array([l['lost'] for l in logs])

rows = {}
print(f'{"제어기":<18}{"기본 로봇":>12}{"무작위 30대":>22}{"가상 실기 10번":>22}')
for name, run in [('9장 정책(기본)', lambda R: batch(theta_nom, R)),
                  ('10장 정책(랜덤화)', lambda R: batch(theta_dr, R)),
                  ('8장 PID(랜덤화)', lambda R: pid_batch(dict(kp=25, kd=0.25, v0=0.9), R))]:
    a = run([NOMINAL]); b = run(test_set); c = run(vreal_set)
    rows[name] = (b, c)
    print(f'{name:<16}{a[0].mean():9.2f} m   {b[0].mean():6.2f} m (성공 {100 * (1 - b[1].mean()):3.0f} %)'
          f'   {c[0].mean():6.2f} m (이탈 {c[1].sum()}/10)')
# %% CODE 04
fig, ax = plt.subplots(1, 2, figsize=(9.6, 3.6))
names = list(rows); colors = ['#9AA0A8', '#4635B1', '#1F7A8C']
ax[0].boxplot([rows[n][0][0] for n in names], tick_labels=names, patch_artist=True,
              boxprops=dict(facecolor='#EDEAFA'), medianprops=dict(color='#15171C'))
ax[0].set_ylabel('12초 진행 거리 [m]'); ax[0].set_title('처음 보는 무작위 로봇 30대'); ax[0].grid(alpha=0.3)
ax[1].bar(names, [100 * (1 - rows[n][1][1].mean()) for n in names], color=colors)
ax[1].set_ylabel('완주율 [%] (12초 동안 이탈 없음)'); ax[1].set_ylim(0, 105); ax[1].set_title('가상 실기 10번')
ax[1].grid(axis='y', alpha=0.3)
for a in ax:
    a.tick_params(axis='x', labelsize=8.5)
plt.tight_layout(); plt.show()
