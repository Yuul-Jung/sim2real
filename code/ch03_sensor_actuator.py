# 3장 — 센서·액추에이터 모델: 라인 센서, 위치 추정, DC 모터 응답
# %% CODE 01
# 라인 센서 5개의 응답: 로봇을 선 위에서 좌우로 −40 ~ +40 mm 옮기며 센서 값을 계산
from s2r_lib import *
import matplotlib.pyplot as plt
rng = np.random.default_rng(0)
offsets = np.linspace(-0.04, 0.04, 161)                     # 선의 위치(로봇 기준, +가 왼쪽)
clean = replace(NOMINAL, sensor_noise=0.0)
S = np.array([line_sensor(SENSOR_Y - e, clean, rng) for e in offsets])   # 센서 i 기준 선까지 거리
print('선이 정중앙(0 mm)일 때 센서 값 :', S[80].round(3))
print('선이 +12 mm(왼쪽)일 때 센서 값 :', S[np.argmin(abs(offsets - 0.012))].round(3))
fig, ax = plt.subplots(figsize=(7.0, 3.4))
for i, c in enumerate(['#D1495B', '#EDAE49', '#15171C', '#1F7A8C', '#4635B1']):
    ax.plot(offsets * 1000, S[:, i], color=c, lw=2, label=f'S{i} (y={SENSOR_Y[i]*1000:+.0f} mm)')
ax.set_xlabel('선의 위치 [mm] (+ = 로봇 왼쪽)'); ax.set_ylabel('센서 값 (0 흰색 ~ 1 검정)')
ax.legend(fontsize=8, ncol=5, loc='upper center', bbox_to_anchor=(0.5, 1.22)); ax.grid(alpha=0.3)
plt.show()
# %% CODE 02
# 센서 5개 → 선 위치 추정(line_position)이 실제 위치를 얼마나 따라가는가 (잡음 없음 / 있음)
est_clean = np.array([line_position(s)[0] for s in S])
noisy = replace(NOMINAL, sensor_noise=0.04)
est_noisy = np.array([line_position(line_sensor(SENSOR_Y - e, noisy, rng))[0] for e in offsets])
inside = np.abs(offsets) <= 0.02
print('±20 mm 안 평균 추정 오차 : 잡음 없음 %.2f mm, 잡음 0.04 %.2f mm' % (
    1000 * np.abs(est_clean - offsets)[inside].mean(), 1000 * np.abs(est_noisy - offsets)[inside].mean()))
seen = np.array([line_position(s)[1] for s in S])
print('선을 보는 범위           : 실제 %.1f ~ %.1f mm (그 밖은 "놓침" → 마지막 방향의 끝값 ±30 mm)' % (
    1000 * offsets[seen].min(), 1000 * offsets[seen].max()))
print('±20 mm에서 추정값        : %.1f / %.1f mm (바깥 센서 하나만 보므로 작게 나옴)' % (
    1000 * est_clean[np.argmin(abs(offsets + 0.02))], 1000 * est_clean[np.argmin(abs(offsets - 0.02))]))
fig, ax = plt.subplots(figsize=(5.6, 3.8))
ax.plot(offsets * 1000, offsets * 1000, ':', color='#9AA0A8', label='이상적 (추정 = 실제)')
ax.plot(offsets * 1000, est_noisy * 1000, '.', color='#D1495B', ms=3, label='잡음 0.04')
ax.plot(offsets * 1000, est_clean * 1000, color='#4635B1', lw=2, label='잡음 없음')
ax.set_xlabel('실제 선 위치 [mm]'); ax.set_ylabel('추정 선 위치 [mm]'); ax.grid(alpha=0.3); ax.legend(fontsize=9)
plt.show()
# %% CODE 03
# DC 모터 계단 응답: 로봇을 들어 올린 상태(바퀴가 허공)에서 듀티 0.5를 넣고 바퀴 속도를 본다
def lifted_step(p, duty=0.5, T=0.3):
    robot = SimRobot(p)
    robot.model.opt.gravity[:] = 0                          # 들어 올린 상태 흉내: 중력 0, 차체는 공중
    robot.data.qpos[2] = 0.2
    ts, ws = [], []
    for k in range(int(T / DT_PHYS)):                       # 물리 주기(2 ms)마다 직접 기록
        wl, _ = robot.wheel_speed()
        robot.data.ctrl[0] = motor_torque(duty * p.v_batt, wl, p, p.gain_l)
        mujoco.mj_step(robot.model, robot.data)
        ts.append(k * DT_PHYS); ws.append(robot.data.qvel[6])
    return np.array(ts), np.array(ws)

t, w = lifted_step(NOMINAL)
p = NOMINAL
J_eff = p.armature + 0.02 * p.wheel_radius ** 2 / 2         # 바퀴 관성 포함
w_ss = p.kt * 0.5 * p.v_batt / (p.kt ** 2 + p.damping * p.R)
tau = J_eff * p.R / (p.kt ** 2 + p.damping * p.R)
k63 = np.argmax(w >= 0.632 * w[-1])
print(f'이론: 정상상태 {w_ss:.2f} rad/s, 시정수 {tau * 1000:.1f} ms')
print(f'MuJoCo: 정상상태 {w[-1]:.2f} rad/s, 63 % 도달 {t[k63] * 1000:.1f} ms')
# %% CODE 04
# 같은 계단 응답을 '가상 실기' 모터로: 정지 마찰 전압(데드존)·저항·마찰·배터리가 다르다
t2, w2 = lifted_step(virtual_real_params())
k63r = np.argmax(w2 >= 0.632 * w2[-1])
print(f'가상 실기: 정상상태 {w2[-1]:.2f} rad/s, 63 % 도달 {t2[k63r] * 1000:.1f} ms')
for d in [0.05, 0.1, 0.2, 0.5, 0.8]:
    a = lifted_step(NOMINAL, d)[1][-1]; b_ = lifted_step(virtual_real_params(), d)[1][-1]
    print(f'듀티 {d:4.2f}: 시뮬레이터 {a:6.2f}  가상 실기 {b_:6.2f} rad/s  (비 {b_ / a:4.2f})')
fig, ax = plt.subplots(figsize=(6.4, 3.4))
ax.plot(t * 1000, w, color='#4635B1', lw=2, label='시뮬레이터 모터')
ax.plot(t2 * 1000, w2, color='#D1495B', lw=2, label='가상 실기 모터')
ax.set_xlabel('시간 [ms]'); ax.set_ylabel('바퀴 각속도 [rad/s]'); ax.grid(alpha=0.3); ax.legend(fontsize=9)
ax.set_title('듀티 0.5 계단 입력 (바퀴를 들어 올린 상태)')
plt.show()
