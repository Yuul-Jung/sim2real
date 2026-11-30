# 7장 — 시스템 식별(System Identification): 실기 기록으로 시뮬레이터를 고친다
# %% CODE 01
# 실험 1: 로봇을 받침대에 올려(바퀴만 허공) 좌우 바퀴에 서로 다른 무작위 계단 듀티를 넣고 엔코더를 기록
from s2r_lib import *
from scipy.optimize import minimize
import matplotlib.pyplot as plt

def random_plan(seed, T=6.0, hold=0.3):
    rng = np.random.default_rng(seed)
    n, h = int(T / DT_CTRL), int(hold / DT_CTRL)
    levels = rng.choice([-0.6, -0.3, 0.0, 0.08, 0.15, 0.3, 0.5, 0.7, 0.9], size=(n // h + 1, 2))
    return np.repeat(levels, h, axis=0)[:n]

def encoder_log(robot, plan):
    """엔코더 틱 → 바퀴 속도(5틱 창 = 50 ms 이동평균) [rad/s], 모양 (샘플 수, 2)"""
    robot.reset(); ticks = []
    for ul, ur in plan:
        robot.step(ul, ur); ticks.append(robot.encoder())
    ticks = np.array(ticks)
    w = np.zeros(ticks.shape)
    w[5:] = (ticks[5:] - ticks[:-5]) * (2 * np.pi / 360) / (5 * DT_CTRL)
    return w

plan_fit = random_plan(1)
w_real_fit = encoder_log(VirtualRealRobot(seed=11, lifted=True), plan_fit)   # 실기에서 받은 기록이라고 생각한다
print('기록 길이:', len(plan_fit), '샘플 (6초 × 100 Hz)')
print('듀티 단계:', sorted(float(v) for v in set(plan_fit.ravel())))
print('처음 0.5초 오른쪽 바퀴 속도(10샘플마다):', w_real_fit[:50:10, 1].round(1))
# %% CODE 02
# 직접 잴 수 있는 값은 잰다(멀티미터로 배터리 7.2 V), 잴 수 없는 모터 값 4개만 기록에 맞춘다(회색상자 식별)
measured = dict(v_batt=7.2)
names = ['R', 'damping', 'deadzone', 'gain_r']
scale = np.array([10, 2e-4, 1, 1])                            # 변수 크기를 1 근처로 맞춰 탐색을 쉽게

def to_params(z, lat, lifted_base=NOMINAL):
    R, b, dz, g = z * scale
    return replace(lifted_base, **measured, R=R, damping=b, deadzone=dz, gain_r=g, latency_steps=lat)

def cost(z, lat):
    if np.any(z <= [0.1, 0, -1, 0]) or z[2] < 0:               # 물리적으로 말이 안 되는 값은 큰 벌점
        return 1e3
    w_sim = encoder_log(SimRobot(to_params(z, lat), lifted=True), plan_fit)
    return np.sqrt(np.mean((w_sim - w_real_fit) ** 2))       # 바퀴 속도 RMSE

fits = {}
for lat in [1, 2, 3, 4, 5]:                                   # 지연은 정수라서 하나씩 해 본다
    z = np.array([1, 1, 0.3, 1.0])                            # 출발점 = 기본값(데드존만 0.3 V로 가정)
    for _ in range(2):                                         # 한 번 더 출발해 국소 최소에 갇힐 위험을 줄인다
        r = minimize(cost, z, args=(lat,), method='Nelder-Mead',
                     options=dict(maxfev=400, xatol=1e-4, fatol=1e-4, adaptive=True))
        z = r.x
    fits[lat] = r
    print(f'지연 {lat * 10:2d} ms: RMSE {r.fun:5.3f} rad/s   '
          + '  '.join(f'{n}={v:.3g}' for n, v in zip(names, r.x * scale)))
lat_best = min(fits, key=lambda L: fits[L].fun)
ident = to_params(fits[lat_best].x, lat_best)
print('선택한 지연:', lat_best * 10, 'ms')
# %% CODE 03
# 검증: 맞출 때 쓰지 않은 실험(다른 듀티 순서, 바닥 주행)에서 기본 시뮬레이터와 식별한 시뮬레이터를 비교
measured_body = dict(body_mass=0.31, wheel_radius=0.0192)    # 저울·캘리퍼로 잰 값도 넣는다
ident = replace(ident, **measured_body)
plan_test = random_plan(2) * 0.8 + 0.1                         # 바닥에서 너무 빨리 돌지 않게 줄인 순서
w_real_test = encoder_log(VirtualRealRobot(seed=12), plan_test)
w_nom = encoder_log(SimRobot(NOMINAL), plan_test)
w_id = encoder_log(SimRobot(ident), plan_test)
rmse = lambda a: np.sqrt(np.mean((a - w_real_test) ** 2))
print(f'검증 RMSE (바닥 주행)  기본 시뮬레이터 {rmse(w_nom):5.2f} rad/s  →  식별한 시뮬레이터 {rmse(w_id):5.2f} rad/s')
true = virtual_real_params()
print('\n(교재용 정답 공개 — 실제 현장에서는 알 수 없는 값)')
print(f'{"항목":<10}{"기본값":>10}{"식별값":>10}{"정답":>10}')
for n in ['R', 'damping', 'deadzone', 'gain_r', 'latency_steps']:
    print(f'{n:<14}{getattr(NOMINAL, n):>10.4g}{getattr(ident, n):>10.4g}{getattr(true, n):>10.4g}')
t = np.arange(len(plan_test)) * DT_CTRL
fig, ax = plt.subplots(figsize=(7.4, 3.2))
ax.plot(t, w_real_test[:, 1], color='#D1495B', lw=1.8, label='가상 실기 (검증용 기록)')
ax.plot(t, w_nom[:, 1], color='#9AA0A8', lw=1.2, label='기본 시뮬레이터')
ax.plot(t, w_id[:, 1], '--', color='#4635B1', lw=1.4, label='식별한 시뮬레이터')
ax.set_xlim(0, 3); ax.set_xlabel('시간 [s]'); ax.set_ylabel('오른쪽 바퀴 [rad/s]'); ax.grid(alpha=0.3); ax.legend(fontsize=8)
plt.tight_layout(); plt.show()
# %% CODE 04
# 실험 2: 센서 보정 — 로봇을 선 위에서 좌우로 천천히 밀며 채널별 흰 바닥 값·검은 선 값을 기록한다
real_p = virtual_real_params()
rng = np.random.default_rng(5)
sweep = np.linspace(-0.04, 0.04, 400)
raw = np.array([line_sensor(SENSOR_Y - e, real_p, rng) for e in sweep])
lo_c = np.median(np.sort(raw, axis=0)[:200], axis=0)          # 아래쪽 절반의 중앙값 = 흰 바닥
hi_c = np.sort(raw, axis=0)[-8:].mean(axis=0)                  # 위쪽 2 %의 평균 = 검은 선
print('채널별 흰 바닥 값:', lo_c.round(3))
print('채널별 검은 선 값:', hi_c.round(3))

def calibrate(s):
    return np.clip((s - lo_c) / (hi_c - lo_c), 0, 1)

err = lambda f: 1000 * np.mean([abs(line_position(f(line_sensor(SENSOR_Y - e, real_p, rng)))[0] - e)
                                for e in np.linspace(-0.02, 0.02, 81)])
print(f'±20 mm 안 위치 추정 오차: 보정 전 {err(lambda s: s):.2f} mm → 보정 후 {err(calibrate):.2f} mm')
# 식별한 시뮬레이터에도 '측정한' 센서 특성을 넣는다: 감도 = max − min, 바탕값 = min, 잡음 = 정지 상태 표준편차
still = np.array([line_sensor(SENSOR_Y - 0.0, real_p, rng) for _ in range(200)])
ident = replace(ident, sensor_gain=tuple((hi_c - lo_c).round(3)), sensor_bias=tuple(lo_c.round(3)),
                sensor_noise=float(still[:, [0, 4]].std(axis=0).mean()))
print('식별한 센서 잡음 표준편차: %.3f' % ident.sensor_noise)
# %% CODE 05
# 식별한 시뮬레이터는 실기의 결과를 미리 맞히는가? — 1장의 '아슬아슬한' 이득, 그리고 식별 시뮬레이터에서 다시 고른 이득
class CalibratedPID(PID):
    def __call__(self, sensors):
        return super().__call__(calibrate(sensors))

def avg(make, ctrl_cls, g, seeds=range(1, 6)):
    logs = [run_episode(make(s), ctrl_cls(**g), T=12) for s in seeds]
    return np.mean([l['progress'] for l in logs]), sum(l['lost'] for l in logs)

nom_sim = lambda s: SimRobot(NOMINAL, seed=s)
id_sim = lambda s: SimRobot(ident, seed=s)
vreal = lambda s: VirtualRealRobot(seed=20 + s)

best = None                                                    # 식별 시뮬레이터에서 이탈 없이 가장 멀리 가는 이득
for kp in [10, 16, 25]:
    for kd in [0.0, 0.25]:
        for v0 in [0.8, 0.9]:
            prog, lost = avg(id_sim, CalibratedPID, dict(kp=kp, kd=kd, v0=v0), seeds=(1, 2, 3))
            if lost == 0 and (best is None or prog > best[0]):
                best = (prog, dict(kp=kp, kd=kd, v0=v0))
print('식별 시뮬레이터에서 고른 이득:', best[1])
print(f'{"제어기":<28}{"기본 시뮬":>14}{"식별 시뮬":>14}{"가상 실기":>14}')
for name, cls, g in [('1장 PID (12, 0.5, 0.9)', PID, dict(kp=12, kd=0.5, v0=0.9)),
                     ('다시 고른 PID + 센서 보정', CalibratedPID, best[1])]:
    cells = [avg(nom_sim, PID, g), avg(id_sim, cls, g), avg(vreal, cls, g)]
    print(f'{name:<26}' + ''.join(f'{p:8.2f} m ({l}/5)' for p, l in cells))
print('괄호 = 5번 중 선 이탈 횟수 (잡음 난수만 다르게)')
