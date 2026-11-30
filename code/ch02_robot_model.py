# 2장 — 차동구동 로봇 모델: 기구학 수식과 MuJoCo 물리 모델
# %% CODE 01
# 바퀴 각속도 → 로봇 전진 속도 v, 회전 속도 ω (차동구동 기구학)
import numpy as np
r, b = 0.020, 0.090               # 바퀴 반지름 [m], 바퀴 간격 [m]

def wheels_to_body(wl, wr):
    v = r * (wr + wl) / 2           # 두 바퀴 속도의 평균 = 전진 속도
    w = r * (wr - wl) / b           # 두 바퀴 속도의 차이 / 간격 = 회전 속도
    return v, w

for wl, wr in [(20, 20), (15, 25), (-10, 10), (0, 20)]:
    v, w = wheels_to_body(wl, wr)
    R = v / w if w != 0 else float('inf')
    print(f'ωL={wl:4} ωR={wr:4} rad/s → v={v:5.3f} m/s  ω={w:6.3f} rad/s  회전반지름 R={R:6.3f} m')
# %% CODE 02
# 기구학만으로 걷기: 같은 바퀴 속도를 4초 유지했을 때의 궤적(오일러 적분, 10 ms 간격)
def kinematic_path(wl, wr, T=4.0, dt=0.01):
    x = y = th = 0.0
    path = [(x, y)]
    for _ in range(int(T / dt)):
        v, w = wheels_to_body(wl, wr)
        x += v * np.cos(th) * dt
        y += v * np.sin(th) * dt
        th += w * dt
        path.append((x, y))
    return np.array(path)

kin = kinematic_path(15, 25)
print('끝 위치 (x, y) =', kin[-1].round(3), ' 원 중심에서의 거리 범위 =',
      np.ptp(np.linalg.norm(kin - [0, 0.18], axis=1)).round(4), 'm')
# %% CODE 03
# 같은 로봇을 MuJoCo 물리 모델로 만들고(s2r_lib 의 make_mjcf) 구조를 확인한다
from s2r_lib import *
robot = SimRobot()
m = robot.model
print('물체(body) 수 :', m.nbody, '→', [m.body(i).name for i in range(m.nbody)])
print('관절(joint)   :', [m.joint(i).name for i in range(m.njnt)])
print('구동기        :', [m.actuator(i).name for i in range(m.nu)])
print('전체 질량     : %.3f kg' % m.body_subtreemass[1])
print('자유도 nq, nv :', m.nq, m.nv, '(자유 관절 7 + 바퀴 2 / 6 + 2)')
# %% CODE 04
# MuJoCo 로봇에 '바퀴 속도 15, 25 rad/s'가 되도록 일정 PWM을 주고, 실제로 나온 v·ω를 기구학 예측과 비교
def body_path(robot, ul, ur, T=4.0):
    robot.reset(); x0, y0, th0 = robot.pose()
    c, s = np.cos(-th0), np.sin(-th0)        # 출발 자세 기준 좌표로 바꾼다
    out, speeds, heads = [], [], []
    for _ in range(int(T / DT_CTRL)):
        robot.step(ul, ur)
        x, y, th = robot.pose()
        out.append((c * (x - x0) - s * (y - y0), s * (x - x0) + c * (y - y0)))
        speeds.append(robot.wheel_speed()); heads.append(th)
    return np.array(out), np.array(speeds), np.unwrap(heads)

p = NOMINAL
duty = lambda w: (w * p.kt + w * p.damping * p.R / p.kt) / p.v_batt   # 무부하 정상상태에서 ω가 되는 듀티
mj_path, mj_speed, mj_th = body_path(SimRobot(), duty(15), duty(25))
wl, wr = mj_speed[-200:].mean(0)                          # 마지막 2초 평균 (정상상태)
w_meas = (mj_th[-1] - mj_th[-201]) / 2.0                 # 실제 회전 속도
v_meas = np.linalg.norm(np.diff(mj_path[-201:], axis=0), axis=1).sum() / 2.0
v_kin, w_kin = wheels_to_body(wl, wr)
print(f'바퀴 속도(측정)   ωL={wl:5.2f}  ωR={wr:5.2f} rad/s   (목표 15, 25)')
print(f'전진 속도 v      기구학 {v_kin:.3f}  MuJoCo {v_meas:.3f} m/s')
print(f'회전 속도 ω      기구학 {w_kin:.3f}  MuJoCo {w_meas:.3f} rad/s')
print(f'회전반지름        기구학 {v_kin / w_kin:.3f}  MuJoCo {v_meas / w_meas:.3f} m')
print(f'유효 바퀴 간격 b_eff = r(ωR−ωL)/ω = {r * (wr - wl) / w_meas * 1000:.1f} mm  (설계값 {b * 1000:.0f} mm)')
# %% CODE 05
import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(6.0, 4.6))
ax.plot(kin[:, 0], kin[:, 1], color='#1F7A8C', lw=2.2, label='기구학 수식 (가속 없음)')
ax.plot(mj_path[:, 0], mj_path[:, 1], '--', color='#4635B1', lw=2.0, label='MuJoCo 물리 (모터 가속·관성 포함)')
ax.plot(0, 0, 'o', color='#15171C', label='출발')
ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.legend(fontsize=9)
ax.set_xlabel('x [m] (출발 방향)'); ax.set_ylabel('y [m]')
ax.set_title('같은 바퀴 속도 명령으로 4초 주행')
plt.show()
