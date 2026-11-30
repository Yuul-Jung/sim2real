# 4장 — 시뮬레이터 안의 라인트레이서: PID 제어와 튜닝
# %% CODE 01
# 기본 PID(kp=10, kd=0.25, 기본 듀티 0.5)로 12초 주행
from s2r_lib import *
import matplotlib.pyplot as plt

def report(name, lg):
    print(f'{name:<22} 진행 {lg["progress"]:5.2f} m ({lg["laps"]:4.2f}바퀴)  평균 오차 {lg["mae_mm"]:5.1f} mm  '
          f'최대 오차 {1000 * np.abs(lg["e_true"]).max():5.1f} mm  이탈 {"예" if lg["lost"] else "-"}')

base = run_episode(SimRobot(), PID(), T=12)
report('기본 PID', base)
# %% CODE 02
# P만 / PD / PID — 항을 하나씩 더하면 무엇이 달라지는가 (같은 기본 듀티 0.7)
for name, g in [('P   (kp=10)', dict(kp=10, kd=0, ki=0)),
                ('PD  (kp=10, kd=0.25)', dict(kp=10, kd=0.25, ki=0)),
                ('PID (+ki=20)', dict(kp=10, kd=0.25, ki=20)),
                ('PID (+ki=100, 과함)', dict(kp=10, kd=0.25, ki=100)),
                ('P 약함 (kp=4)', dict(kp=4, kd=0, ki=0))]:
    report(name, run_episode(SimRobot(), PID(v0=0.7, **g), T=12))
# %% CODE 03
# 속도를 올리면? 기본 듀티 0.4 ~ 1.0 에서 같은 PD 이득
for v0 in [0.4, 0.6, 0.8, 0.9, 1.0]:
    report(f'v0={v0:.1f}', run_episode(SimRobot(), PID(kp=10, kd=0.25, v0=v0), T=12))
# %% CODE 04
# 격자 탐색: kp × kd 를 바꿔 가며 기본 듀티 0.9에서 12초 동안의 진행 거리와 평균 오차를 잰다
kps = [4, 6, 10, 16, 25, 40]
kds = [0.0, 0.1, 0.25, 0.5, 1.0]
prog = np.zeros((len(kds), len(kps))); mae = np.zeros_like(prog)
for i, kd in enumerate(kds):
    for j, kp in enumerate(kps):
        lg = run_episode(SimRobot(), PID(kp=kp, kd=kd, v0=0.9), T=12)
        prog[i, j] = lg['progress'] if not lg['lost'] else -lg['progress']   # 이탈은 음수로 표시
        mae[i, j] = lg['mae_mm']
best = np.unravel_index(np.where(prog > 0, -mae, -1e9).argmax(), prog.shape)
print('이탈 없이 평균 오차가 가장 작은 조합: kp=%g, kd=%g → 진행 %.2f m, 평균 오차 %.1f mm' % (
    kps[best[1]], kds[best[0]], prog[best], mae[best]))
fig, ax = plt.subplots(figsize=(6.6, 3.6))
im = ax.imshow(np.where(prog > 0, mae, np.nan), cmap='viridis_r', aspect='auto')
for i in range(len(kds)):
    for j in range(len(kps)):
        ax.text(j, i, '이탈' if prog[i, j] < 0 else f'{mae[i, j]:.1f}', ha='center', va='center',
                fontsize=9, color='#D1495B' if prog[i, j] < 0 else 'white')
ax.set_xticks(range(len(kps)), kps); ax.set_yticks(range(len(kds)), kds)
ax.set_xlabel('kp'); ax.set_ylabel('kd'); ax.set_title('평균 선 오차 [mm] (기본 듀티 0.9, 시뮬레이터)')
fig.colorbar(im, ax=ax, label='mm')
plt.show()
# %% CODE 05
# 가장 좋은 조합의 시간 응답: 선 오차와 좌우 PWM 듀티 명령
# (기록은 제어기가 낸 명령값이고, 로봇은 ±1을 넘는 명령을 ±1로 자른다)
kp_b, kd_b = kps[best[1]], kds[best[0]]
lg = run_episode(SimRobot(), PID(kp=kp_b, kd=kd_b, v0=0.9), T=12)
fig, ax = plt.subplots(2, 1, figsize=(7.2, 4.6), sharex=True)
ax[0].plot(lg['t'], lg['e_true'] * 1000, color='#15171C', lw=1.2, label='실제 선 오차')
ax[0].plot(lg['t'], lg['e_est'] * 1000, color='#4635B1', lw=1.0, alpha=0.8, label='센서 추정')
ax[0].set_ylabel('선 위치 [mm]'); ax[0].legend(fontsize=8, ncol=2); ax[0].grid(alpha=0.3)
ax[1].plot(lg['t'], lg['ul'], color='#1F7A8C', lw=1.0, label='왼쪽 듀티')
ax[1].plot(lg['t'], lg['ur'], color='#D1495B', lw=1.0, label='오른쪽 듀티')
ax[1].axhline(1.0, color='#15171C', ls='--', lw=1); ax[1].text(0.1, 1.04, '듀티 한계 1.0 (넘는 명령은 잘림)', fontsize=8)
ax[1].set_ylabel('PWM 듀티 명령'); ax[1].set_xlabel('시간 [s]'); ax[1].legend(fontsize=8, ncol=2); ax[1].grid(alpha=0.3)
ax[0].set_title(f'kp={kp_b}, kd={kd_b}, 기본 듀티 0.9')
plt.show()
