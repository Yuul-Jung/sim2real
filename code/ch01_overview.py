# 1장 — 심투리얼 개요와 실습 환경
# %% CODE 01
# 실습에 쓰는 라이브러리와 버전 확인
import platform
import numpy as np, scipy, matplotlib, mujoco, pybullet

print('Python    ', platform.python_version())
print('NumPy     ', np.__version__)
print('SciPy     ', scipy.__version__)
print('Matplotlib', matplotlib.__version__)
print('MuJoCo    ', mujoco.__version__)
print('PyBullet  ', 'API', pybullet.getAPIVersion())
# %% CODE 02
# 가장 작은 MuJoCo 예제: 10 cm 높이에서 상자를 떨어뜨리고 0.1초마다 높이를 읽는다
xml = """
<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <geom type="plane" size="1 1 0.1"/>
    <body pos="0 0 0.1"><freejoint/><geom type="box" size="0.02 0.02 0.02" mass="0.1"/></body>
  </worldbody>
</mujoco>"""
model = mujoco.MjModel.from_xml_string(xml)   # 모델(변하지 않는 값: 모양·질량·관절)
data = mujoco.MjData(model)                   # 상태(변하는 값: 위치·속도·시간)
for k in range(6):
    print(f't = {data.time:.1f} s   높이 z = {data.qpos[2]*100:6.2f} cm')
    for _ in range(50):                       # 0.002 s × 50 = 0.1 s
        mujoco.mj_step(model, data)
# %% CODE 03
# 공통 부품을 불러와 '시뮬레이터가 아는 로봇'과 '가상 실기'의 값을 나란히 본다
from s2r_lib import *
from dataclasses import asdict

sim, real = asdict(NOMINAL), asdict(virtual_real_params())
print('항목            시뮬레이터 → 가상 실기')
for k in sim:
    if sim[k] != real[k]:
        print(f'{k:<15} {sim[k]!s:>16} → {real[k]!s}')
print('트랙 길이 = %.2f m, 가장 급한 굽이 반지름 = %.3f m' % (TRACK['length'], 1 / np.abs(TRACK['kappa']).max()))
# %% CODE 04
# 같은 PID 제어기를 두 로봇에 그대로 올려 12초 달린다 — 심투리얼 격차를 한눈에
ctrl_gain = dict(kp=12.0, kd=0.5, v0=0.9)        # 시뮬레이터에서 문제없이 도는 값 (v0 = 기본 PWM 듀티 90 %)
log_sim = run_episode(SimRobot(), PID(**ctrl_gain), T=12)
log_real = run_episode(VirtualRealRobot(), PID(**ctrl_gain), T=12)
for name, lg in [('시뮬레이터', log_sim), ('가상 실기', log_real)]:
    print(f'{name:6}  진행 {lg["progress"]:5.2f} m   평균 선 오차 {lg["mae_mm"]:5.1f} mm   '
          f'이탈 {"예" if lg["lost"] else "아니오"}   주행 시간 {lg["t"][-1]:.2f} s')
# %% CODE 05
# 두 로봇의 주행 궤적을 트랙 위에 겹쳐 그린다
import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(7.2, 5.0))
P = TRACK['P']
ax.plot(np.r_[P[:, 0], P[0, 0]], np.r_[P[:, 1], P[0, 1]], color='#15171C', lw=6, alpha=0.18, label='트랙(검은 선)')
ax.plot(log_sim['x'], log_sim['y'], color='#4635B1', lw=1.8, label='시뮬레이터')
ax.plot(log_real['x'], log_real['y'], color='#D1495B', lw=1.8, label='가상 실기')
ax.plot(log_real['x'][-1], log_real['y'][-1], 'x', color='#D1495B', ms=10, mew=2.5)
ax.plot(P[0, 0], P[0, 1], 'o', color='#15171C', ms=7, label='출발점')
ax.set_aspect('equal'); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
ax.set_title('같은 제어기, 다른 결과 (kp=12, kd=0.5, 기본 듀티 0.9)')
ax.legend(loc='center', fontsize=9); ax.grid(alpha=0.3)
plt.show()
