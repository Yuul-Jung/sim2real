# 9장 — 시뮬레이터에서 정책 학습: 작은 신경망을 교차 엔트로피 방법(CEM)으로 훈련
# %% CODE 01
# 정책 = 센서 5개 + 직전 듀티 2개를 받아 좌우 듀티를 내는 신경망. 처음에는 무작위 가중치
from s2r_lib import *
import matplotlib.pyplot as plt
rng = np.random.default_rng(1)
theta0 = rng.normal(0, 0.5, N_PARAM)
pi = MLPPolicy(theta0)
print('학습할 값(가중치·편향) 수:', N_PARAM)
print('센서 [0, 0.2, 1, 0.2, 0] 입력 → 듀티', pi(np.array([0, 0.2, 1, 0.2, 0])).round(3))
lg = run_episode(SimRobot(), MLPPolicy(theta0), T=8)
print('무작위 정책 8초: 진행 %.2f m, 이탈 %s, 보상 %.2f' % (lg['progress'], lg['lost'], episode_return(theta0, [NOMINAL])))
# %% CODE 02
# 기본 시뮬레이터 한 대에서 30회차 학습 (후보 24개 × 30회 = 720판)
import time
t0 = time.time()
theta_nom, hist_nom = cem(lambda it: [NOMINAL], iters=30, seed=0)
np.save('policies/policy_nominal.npy', theta_nom)
print('학습 시간 %.0f초, 저장: policies/policy_nominal.npy' % (time.time() - t0))
# %% CODE 03
# 학습한 정책을 기본 시뮬레이터에서 12초 — 4장 PID와 비교
def report(name, lg):
    print(f'{name:<20} 진행 {lg["progress"]:5.2f} m  평균 오차 {lg["mae_mm"]:5.1f} mm  이탈 {"예" if lg["lost"] else "-"}')

lg_pol = run_episode(SimRobot(), MLPPolicy(theta_nom), T=12)
lg_pid = run_episode(SimRobot(), PID(kp=40, kd=0.0, v0=0.9), T=12)
report('학습 정책 (CEM)', lg_pol)
report('4장 최고 PID', lg_pid)
print('정책의 평균 듀티: 왼쪽 %.2f, 오른쪽 %.2f / 듀티가 ±0.95를 넘은 비율 %.0f %%' % (
    lg_pol['ul'].mean(), lg_pol['ur'].mean(), 100 * np.mean(np.abs(np.r_[lg_pol['ul'], lg_pol['ur']]) > 0.95)))
# %% CODE 04
fig, ax = plt.subplots(1, 2, figsize=(9.4, 3.6))
ax[0].plot(hist_nom[:, 0], color='#4635B1', lw=2, label='회차 최고')
ax[0].plot(hist_nom[:, 1], color='#9AA0A8', lw=1.5, label='회차 평균')
ax[0].set_xlabel('회차'); ax[0].set_ylabel('보상'); ax[0].grid(alpha=0.3); ax[0].legend(fontsize=8); ax[0].set_title('학습 곡선')
ax[1].plot(lg_pol['t'], lg_pol['ul'], color='#1F7A8C', lw=0.9, label='왼쪽 듀티')
ax[1].plot(lg_pol['t'], lg_pol['ur'], color='#D1495B', lw=0.9, label='오른쪽 듀티')
ax[1].set_xlim(0, 4); ax[1].set_xlabel('시간 [s]'); ax[1].grid(alpha=0.3); ax[1].legend(fontsize=8)
ax[1].set_title('학습 정책의 출력 (처음 4초)')
plt.tight_layout(); plt.show()
