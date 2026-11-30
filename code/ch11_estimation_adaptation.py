# 11장 — 갭을 줄이는 제어 구조: 바퀴 속도 루프, 속도 여유, 상태 추정
# %% CODE 01
# 문제 확인: 같은 듀티(0.6, 0.6)로 '직진'을 명령했을 때 3초 뒤 방향이 얼마나 틀어지는가
from s2r_lib import *
import matplotlib.pyplot as plt

def straight_test(robot, ctrl, T=3.0):
    robot.reset(); _, _, th0 = robot.pose()
    for _ in range(int(T / DT_CTRL)):
        robot.step(*ctrl())
    return np.degrees(np.angle(np.exp(1j * (robot.pose()[2] - th0))))

for name, r in [('시뮬레이터', SimRobot()), ('가상 실기', VirtualRealRobot())]:
    print(f'{name:<6} 같은 듀티 0.6 직진 3초 → 방향 변화 {straight_test(r, lambda: (0.6, 0.6)):+6.1f}°')
# %% CODE 02
# 해결: 바퀴 속도 루프 — 바깥 제어기는 '바퀴 속도 목표'를 내고, 안쪽 PI가 엔코더로 그 속도를 맞춘다.
# 모터 세기·데드존·배터리 차이를 안쪽 루프가 흡수하므로, 바깥 제어기는 그 차이를 덜 본다.
class WheelSpeedLoop:
    def __init__(self, robot, kp=0.03, ki=3.0, kff=1 / 30):
        self.robot, self.kp, self.ki, self.kff = robot, kp, ki, kff
        self.ticks = [robot.encoder()] * 4; self.i = np.zeros(2)

    def speed(self):
        """엔코더 3주기(30 ms) 이동평균 속도 [rad/s]"""
        self.ticks = self.ticks[1:] + [self.robot.encoder()]
        return (self.ticks[-1] - self.ticks[0]) * (2 * np.pi / 360) / (3 * DT_CTRL)

    def __call__(self, target):
        err = target - self.speed()
        self.i = np.clip(self.i + err * DT_CTRL, -0.3 / self.kff, 0.3 / self.kff)   # 적분 제한
        return self.kff * target + self.kp * err + self.kff * self.ki * self.i       # 듀티

for name, r in [('시뮬레이터', SimRobot()), ('가상 실기', VirtualRealRobot())]:
    loop = WheelSpeedLoop(r)
    print(f'{name:<6} 속도 루프로 18 rad/s 직진 3초 → 방향 변화 {straight_test(r, lambda: loop(np.array([18.0, 18.0]))):+6.1f}°')

# 같은 속도 목표 순서에 대한 바퀴 속도: 듀티로 직접 줄 때(6장)와 속도 루프를 쓸 때의 갭
targets = np.repeat([[0, 0], [9, 9], [18, 18], [6, 17], [22, 22]], [20, 80, 80, 60, 60], axis=0).astype(float)
def run_targets(robot, use_loop):
    robot.reset(); loop = WheelSpeedLoop(robot); out = []
    for tg in targets:
        robot.step(*(loop(tg) if use_loop else tg / 30.0))       # 루프 없음: 듀티 = 목표/30 (시뮬레이터 기준 환산)
        out.append(robot.wheel_speed())
    return np.array(out)
res = {}
for use_loop in (False, True):
    a, b = run_targets(SimRobot(), use_loop), run_targets(VirtualRealRobot(), use_loop)
    res[use_loop] = (a, b)
    print(f'{"속도 루프" if use_loop else "듀티 직접":<6}  시뮬 대 실기 바퀴 속도 RMSE {np.sqrt(np.mean((a - b) ** 2)):4.2f} rad/s'
          f'   목표 대 실기 RMSE {np.sqrt(np.mean((targets - b)[20:] ** 2)):4.2f} rad/s')
t = np.arange(len(targets)) * DT_CTRL
fig, ax = plt.subplots(1, 2, figsize=(9.6, 3.2), sharey=True)
for k, (use_loop, title) in enumerate([(False, '듀티 직접 (루프 없음)'), (True, '바퀴 속도 루프')]):
    a, b = res[use_loop]
    ax[k].plot(t, targets[:, 0], color='#9AA0A8', lw=1, label='목표')
    ax[k].plot(t, a[:, 0], color='#4635B1', lw=1.4, label='시뮬레이터')
    ax[k].plot(t, b[:, 0], color='#D1495B', lw=1.4, label='가상 실기')
    ax[k].set_title(title); ax[k].set_xlabel('시간 [s]'); ax[k].grid(alpha=0.3)
ax[0].set_ylabel('왼쪽 바퀴 [rad/s]'); ax[0].legend(fontsize=8)
plt.tight_layout(); plt.show()
# %% CODE 03
# 닫힌 루프: 바깥 PID는 그대로 두고, 듀티 대신 '바퀴 속도 목표 = 듀티 × W' 를 안쪽 루프에 준다
class LoopPID(PID):
    def __init__(self, robot, W=25.0, **g):
        super().__init__(**g); self.loop = WheelSpeedLoop(robot); self.W = W

    def __call__(self, sensors):
        ul, ur = super().__call__(sensors)
        return self.loop(np.array([ul, ur]) * self.W)

def sim_vs_real(make_ctrl, seeds=(1, 2, 3)):
    out = []
    for make_robot in (lambda s: SimRobot(seed=s), lambda s: VirtualRealRobot(seed=20 + s)):
        logs = []
        for s in seeds:
            r = make_robot(s); logs.append(run_episode(r, make_ctrl(r), T=12))
        out.append((np.mean([l['progress'] for l in logs]), sum(l['lost'] for l in logs)))
    return out

gains = [dict(kp=12, kd=0.5, v0=0.9), dict(kp=10, kd=0.25, v0=0.8), dict(kp=16, kd=0.0, v0=0.9),
         dict(kp=25, kd=0.25, v0=0.9), dict(kp=40, kd=0.0, v0=0.9)]
print('바깥 PID 이득              듀티 직접: 시뮬 / 실기 / 갭       속도 루프: 시뮬 / 실기 / 갭')
gaps = {False: [], True: []}
for g in gains:
    row = f"kp={g['kp']:<3} kd={g['kd']:<4} v0={g['v0']:<4}"
    for use_loop in (False, True):
        (ps, ls), (pr, lr) = sim_vs_real(lambda r: LoopPID(r, **g) if use_loop else PID(**g))
        gaps[use_loop].append(abs(ps - pr))
        row += f'   {ps:4.2f}({ls}) / {pr:4.2f}({lr}) / {abs(ps - pr):4.2f}'
    print(row)
print('평균 갭: 듀티 직접 %.2f m → 속도 루프 %.2f m   (괄호 = 3번 중 이탈)' % (np.mean(gaps[False]), np.mean(gaps[True])))
# %% CODE 04
# 속도 여유(헤드룸): 목표 속도 상한 W를 바꾸면? — 가장 약한 로봇도 낼 수 있는 속도 안에서 목표를 정해야 한다
test_set = [sample_params(np.random.default_rng(500 + i)) for i in range(30)]   # 8장 평가용 무작위 로봇
g = dict(kp=12, kd=0.5, v0=0.9)
for W in [20, 25, 30]:
    (ps, ls), (pr, lr) = sim_vs_real(lambda r: LoopPID(r, W=W, **g))
    rnd = []
    for i, p in enumerate(test_set):
        r = SimRobot(p, seed=i); rnd.append(run_episode(r, LoopPID(r, W=W, **g), T=12))
    print(f'W={W} rad/s (직진 목표 {g["v0"] * W:4.1f})  시뮬 {ps:4.2f} m({ls})  실기 {pr:4.2f} m({lr})  '
          f'무작위 30대 성공률 {100 * np.mean([not l["lost"] for l in rnd]):5.1f} %, 평균 {np.mean([l["progress"] for l in rnd]):4.2f} m')
# %% CODE 05
# 상태 추정 맛보기: 칼만 필터로 선 위치와 그 변화율을 함께 추정 — 미분항에 들어가는 잡음을 줄인다
class LineKF:
    def __init__(self, q=10.0, r=1e-5):          # q: 변화율이 바뀌는 정도, r: 측정 잡음 분산 (실험으로 고름)
        self.x = np.zeros(2); self.P = np.eye(2) * 1e-4
        self.F = np.array([[1, DT_CTRL], [0, 1]])
        self.Q = q * np.array([[DT_CTRL ** 3 / 3, DT_CTRL ** 2 / 2], [DT_CTRL ** 2 / 2, DT_CTRL]])
        self.R = r

    def __call__(self, z):
        self.x = self.F @ self.x; self.P = self.F @ self.P @ self.F.T + self.Q        # 예측
        K = self.P[:, 0] / (self.P[0, 0] + self.R)                                     # 보정
        self.x = self.x + K * (z - self.x[0]); self.P = self.P - np.outer(K, self.P[0])
        return self.x.copy()

robot = VirtualRealRobot(seed=3); robot.reset(); ctrl = LoopPID(robot, kp=12, kd=0.5, v0=0.9); kf = LineKF()
rows = []
for _ in range(500):
    s, e_true, _ = robot.read()
    z = line_position(s, ctrl.last)[0]
    rows.append((z, e_true, *kf(z)))
    robot.step(*ctrl(s))
z, e, ef, de = np.array(rows).T
d_raw, d_true = np.diff(z) / DT_CTRL, np.diff(e) / DT_CTRL
print('선 위치 RMSE      측정 %.2f mm, 필터 %.2f mm' % (1000 * np.sqrt(np.mean((z - e) ** 2)), 1000 * np.sqrt(np.mean((ef - e) ** 2))))
print('변화율 오차 RMSE  측정 차분 %.3f m/s → 필터 %.3f m/s' % (np.sqrt(np.mean((d_raw - d_true) ** 2)), np.sqrt(np.mean((de[1:] - d_true) ** 2))))
fig, ax = plt.subplots(figsize=(7.2, 3.0))
t = np.arange(len(z) - 1) * DT_CTRL
ax.plot(t, d_raw, color='#D1495B', lw=0.7, alpha=0.7, label='측정 차분 de/dt')
ax.plot(t, de[1:], color='#4635B1', lw=1.5, label='칼만 필터 추정')
ax.plot(t, d_true, '--', color='#15171C', lw=1.0, label='실제')
ax.set_xlim(1, 3); ax.set_ylim(-0.4, 0.4); ax.set_xlabel('시간 [s]'); ax.set_ylabel('선 위치 변화율 [m/s]'); ax.legend(fontsize=8, ncol=3); ax.grid(alpha=0.3)
plt.tight_layout(); plt.show()
