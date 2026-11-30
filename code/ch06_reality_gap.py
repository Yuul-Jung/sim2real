# 6장 — 리얼리티 갭(Reality Gap) 측정: 무엇이, 얼마나, 왜 다른가
# %% CODE 01
# 같은 실험 계획(듀티 순서)을 시뮬레이터와 가상 실기에 넣고, 실제 로봇도 읽을 수 있는 값(엔코더)만 기록
from s2r_lib import *
import matplotlib.pyplot as plt

plan = ([(0.0, 0.0)] * 20 + [(0.3, 0.3)] * 80 + [(0.6, 0.6)] * 80 +
        [(0.2, 0.6)] * 60 + [(0.8, 0.8)] * 60 + [(0.0, 0.0)] * 50)       # 3.5초, 100 Hz

def experiment(robot):
    """반환: 시간, 명령 듀티, 엔코더로 계산한 바퀴 속도(5틱 창 = 50 ms 이동평균), 위치"""
    robot.reset()
    ticks, xy = [], []
    for ul, ur in plan:
        robot.step(ul, ur)
        ticks.append(robot.encoder()); xy.append(robot.pose()[:2])
    ticks = np.array(ticks)
    speed = np.zeros_like(ticks, dtype=float)
    speed[5:] = (ticks[5:] - ticks[:-5]) * (2 * np.pi / 360) / (5 * DT_CTRL)
    return np.arange(len(plan)) * DT_CTRL, np.array(plan), speed, np.array(xy)

t, U, w_sim, xy_sim = experiment(SimRobot())
_, _, w_real, xy_real = experiment(VirtualRealRobot())
print('구간별 평균 바퀴 속도 [rad/s] (각 구간 마지막 0.3초)  왼쪽/오른쪽')
for name, end in [('듀티 0.3 직진', 100), ('듀티 0.6 직진', 180), ('0.2/0.6 굽이', 240), ('듀티 0.8 직진', 300)]:
    a, b = w_sim[end - 30:end].mean(0), w_real[end - 30:end].mean(0)
    print(f'  {name:<12} 시뮬레이터 {a[0]:5.1f}/{a[1]:5.1f}   가상 실기 {b[0]:5.1f}/{b[1]:5.1f}')
# %% CODE 02
fig, ax = plt.subplots(2, 1, figsize=(7.4, 4.8), sharex=True)
for k, side in enumerate(['왼쪽', '오른쪽']):
    ax[k].plot(t, w_sim[:, k], color='#4635B1', lw=1.4, label='시뮬레이터')
    ax[k].plot(t, w_real[:, k], color='#D1495B', lw=1.4, label='가상 실기')
    ax2 = ax[k].twinx(); ax2.step(t, U[:, k], color='#9AA0A8', lw=1, where='post'); ax2.set_ylabel('듀티', color='#676D78')
    ax[k].set_ylabel(f'{side} 바퀴 [rad/s]'); ax[k].grid(alpha=0.3); ax[k].legend(fontsize=8, loc='upper left')
ax[1].set_xlabel('시간 [s]')
ax[0].set_title('같은 듀티 명령(회색)에 대한 엔코더 속도')
plt.tight_layout(); plt.show()
# %% CODE 03
# 갭을 숫자로: 정상상태 이득 비, 지연(상호상관), 속도 RMSE, 끝 위치 차이
def lag_ms(a, b):
    """b가 a보다 몇 ms 늦은가: 미분(가속 구간)끼리의 상호상관이 가장 큰 이동량"""
    da, db = np.diff(a), np.diff(b)
    lags = range(0, 15)
    return DT_CTRL * 1000 * max(lags, key=lambda L: np.dot(da[:len(da) - L], db[L:]))

ratio = [w_real[150:180, k].mean() / w_sim[150:180, k].mean() for k in (0, 1)]
print('정상상태 이득 비 (듀티 0.6, 실기/시뮬레이터)  왼쪽 %.2f  오른쪽 %.2f' % tuple(ratio))
print('응답 지연(상호상관)                           왼쪽 %.0f ms  오른쪽 %.0f ms' % (lag_ms(w_sim[:, 0], w_real[:, 0]), lag_ms(w_sim[:, 1], w_real[:, 1])))
print('바퀴 속도 RMSE                                 %.2f rad/s' % np.sqrt(((w_sim - w_real) ** 2).mean()))
print('3.5초 뒤 위치 차이                             %.0f mm' % (1000 * np.linalg.norm(xy_sim[-1] - xy_real[-1])))
# %% CODE 04
# 어떤 차이가 가장 큰 영향을 주는가: 시뮬레이터 값에서 '한 항목씩만' 가상 실기 값으로 바꿔 닫힌 루프 주행
from dataclasses import asdict
real = virtual_real_params()
diff_keys = [k for k in asdict(NOMINAL) if asdict(NOMINAL)[k] != asdict(real)[k]]
gain = dict(kp=12, kd=0.5, v0=0.9)                     # 1장에서 가상 실기가 선을 놓친 제어기

def score(p, seeds=(1, 2, 3)):
    logs = [run_episode(SimRobot(p, seed=s), PID(**gain), T=12) for s in seeds]
    return np.mean([l['progress'] for l in logs]), sum(l['lost'] for l in logs)

base_prog, _ = score(NOMINAL)
rows = []
for k in diff_keys:
    prog, lost = score(replace(NOMINAL, **{k: getattr(real, k)}))
    rows.append((k, prog, lost))
rows.sort(key=lambda r: r[1])
print(f'기준(시뮬레이터 그대로): 진행 {base_prog:.2f} m')
for k, prog, lost in rows:
    print(f'  {k:<15} 만 바꾸면 → 진행 {prog:5.2f} m ({prog - base_prog:+5.2f})  이탈 {lost}/3')
prog, lost = score(real)
print(f'  {"12개 모두":<13} 바꾸면 → 진행 {prog:5.2f} m ({prog - base_prog:+5.2f})  이탈 {lost}/3')
# %% CODE 05
fig, ax = plt.subplots(figsize=(6.8, 3.8))
names = [r[0] for r in rows]; vals = [r[1] - base_prog for r in rows]
ax.barh(names, vals, color=['#D1495B' if r[2] else '#4635B1' for r in rows])
ax.axvline(0, color='#15171C', lw=1); ax.invert_yaxis(); ax.grid(axis='x', alpha=0.3)
ax.set_xlabel('12초 진행 거리 변화 [m] (빨강 = 한 번 이상 선 이탈)')
ax.set_title('한 항목씩 실기 값으로 바꿨을 때의 영향 (kp=12, kd=0.5, v0=0.9)')
plt.tight_layout(); plt.show()
