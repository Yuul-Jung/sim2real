# s2r_lib.py — 모든 장이 함께 쓰는 공통 부품 (로봇 모델·트랙·센서·모터·제어기·실행기)
# 본문에서는 '# %% CODE NN' 블록 단위로 풀이한다. 블록 순서가 곧 설명 순서다.
# %% CODE 01
# ── 1. 로봇 파라미터: 시뮬레이터가 '알고 있는' 값과 실제 로봇의 값을 같은 틀로 적는다 ──
from dataclasses import dataclass, field, replace
import numpy as np
import mujoco

@dataclass
class RobotParams:
    # 기구 (단위: m, kg)
    body_mass: float = 0.25        # 차체 질량
    wheel_radius: float = 0.020    # 바퀴 반지름
    track_width: float = 0.090     # 좌우 바퀴 간격
    wheel_friction: float = 1.0    # 바퀴-바닥 마찰계수
    # DC 모터 (바퀴 축 기준으로 감속기를 포함한 값)
    kt: float = 0.19               # 토크 상수 [N·m/A] = 역기전력 상수 [V·s/rad]
    R: float = 10.0                # 권선 저항 [Ω]
    armature: float = 1.0e-4       # 감속기·회전자 등가 관성 [kg·m²]
    damping: float = 2.0e-4        # 축 점성 마찰 [N·m·s/rad]
    deadzone: float = 0.0          # 정지 마찰 때문에 안 도는 전압 [V]
    gain_l: float = 1.0            # 좌우 모터 편차(1.0 = 같음)
    gain_r: float = 1.0
    v_batt: float = 6.0            # 배터리 전압 [V] — 제어기는 PWM 듀티(−1~1)를 내고 실제 전압 = 듀티 × v_batt
    # 제어·센서
    latency_steps: int = 0         # 명령이 늦게 도착하는 제어 주기 수 (1주기 = 10 ms)
    sensor_noise: float = 0.01     # 센서 잡음 (0~1 정규화 값 기준 표준편차)
    sensor_gain: tuple = (1, 1, 1, 1, 1)    # 채널별 감도
    sensor_bias: tuple = (0, 0, 0, 0, 0)    # 채널별 바탕값 차이
    sensor_x: float = 0.060        # 차축에서 센서 줄까지 앞쪽 거리 [m]

NOMINAL = RobotParams()            # 시뮬레이터의 기본값(설계도·데이터시트 값)
SENSOR_Y = np.array([0.024, 0.012, 0.0, -0.012, -0.024])  # 센서 5개 좌우 위치 [m], +가 왼쪽
LINE_W = 0.018                     # 검은 선 폭 [m]
DT_CTRL, DT_PHYS = 0.01, 0.002     # 제어 주기 100 Hz, 물리 계산 500 Hz
# %% CODE 02
# ── 2. 트랙: 제어점 7개를 지나는 닫힌 곡선(주기 스플라인)을 1 mm 간격 점으로 만든다 ──
from scipy.interpolate import CubicSpline

CTRL_PTS = np.array([[0.0, 0.0], [0.6, 0.0], [1.0, 0.25], [0.8, 0.6],
                     [0.4, 0.45], [0.0, 0.7], [-0.35, 0.4], [0.0, 0.0]])

def make_track(n=3600):
    u = np.r_[0, np.cumsum(np.linalg.norm(np.diff(CTRL_PTS, axis=0), axis=1))]
    cs = CubicSpline(u, CTRL_PTS, bc_type='periodic')
    uu = np.linspace(0, u[-1], n, endpoint=False)
    P, dP, ddP = cs(uu), cs(uu, 1), cs(uu, 2)
    seg = np.linalg.norm(np.diff(np.vstack([P, P[:1]]), axis=0), axis=1)
    s = np.r_[0, np.cumsum(seg)[:-1]]                      # 시작점부터의 길이
    T = dP / np.linalg.norm(dP, axis=1, keepdims=True)    # 접선 방향
    kappa = (dP[:, 0] * ddP[:, 1] - dP[:, 1] * ddP[:, 0]) / np.linalg.norm(dP, axis=1) ** 3
    return {'P': P, 'T': T, 's': s, 'length': seg.sum(), 'kappa': kappa}

TRACK = make_track()

def track_frame(q, track=TRACK):
    """점들 q(N×2)마다 가장 가까운 선 위 점의 번호와 '부호 있는 거리'(선이 점의 왼쪽이면 +)."""
    d2 = ((q[:, None, :] - track['P'][None, :, :]) ** 2).sum(-1)
    i = d2.argmin(1)
    v = q - track['P'][i]
    T = track['T'][i]
    lat = T[:, 0] * v[:, 1] - T[:, 1] * v[:, 0]          # 점이 선의 왼쪽이면 +
    return i, -lat                                        # 선은 점 기준으로 반대쪽
# %% CODE 03
# ── 3. MuJoCo 모델(MJCF): 차체(기판 + 앞쪽 배터리) + 바퀴 2개(경첩) + 앞쪽 볼 캐스터 ──
# 무게 중심을 차축보다 앞(약 34 mm)에 두어 캐스터가 늘 바닥을 누르게 한다(뒤로 들리는 현상 방지)
def make_mjcf(p=NOMINAL):
    r, hw = p.wheel_radius, p.track_width / 2
    return f"""
<mujoco model="line_robot">
  <option timestep="{DT_PHYS}" integrator="implicitfast" cone="elliptic"/>
  <worldbody>
    <geom name="floor" type="plane" size="3 3 0.1" friction="{p.wheel_friction} 0.005 0.0001"/>
    <body name="chassis" pos="0 0 {r}">
      <freejoint/>
      <geom name="board" type="box" size="0.05 0.04 0.006" pos="0.02 0 0.012" mass="{0.6 * p.body_mass}" rgba="0.27 0.21 0.69 1"/>
      <geom name="battery" type="box" size="0.015 0.025 0.006" pos="0.055 0 0.0" mass="{0.4 * p.body_mass}" rgba="0.9 0.7 0.2 1"/>
      <geom name="caster" type="sphere" size="{r/2}" pos="0.07 0 {-r/2}" mass="0.005" condim="1" priority="1" rgba="0.5 0.5 0.5 1"/>
      <site name="center" pos="0 0 0"/>
      <site name="sensor" pos="{p.sensor_x} 0 {-r}"/>
      <body name="wheel_l" pos="0 {hw} 0">
        <joint name="hinge_l" type="hinge" axis="0 1 0" armature="{p.armature}" damping="{p.damping}"/>
        <geom type="cylinder" size="{r} 0.005" euler="90 0 0" mass="0.02" rgba="0.1 0.1 0.1 1"/>
      </body>
      <body name="wheel_r" pos="0 {-hw} 0">
        <joint name="hinge_r" type="hinge" axis="0 1 0" armature="{p.armature}" damping="{p.damping}"/>
        <geom type="cylinder" size="{r} 0.005" euler="90 0 0" mass="0.02" rgba="0.1 0.1 0.1 1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="m_l" joint="hinge_l" ctrlrange="-1 1"/>
    <motor name="m_r" joint="hinge_r" ctrlrange="-1 1"/>
  </actuator>
</mujoco>"""
# %% CODE 04
# ── 4. 센서·모터 모델: 시뮬레이터 안에서 '부품'이 하는 일을 수식으로 흉내 낸다 ──
from math import erf, sqrt
_erf = np.vectorize(erf)

def line_sensor(d, p, rng):
    """선과의 좌우 거리 d(5개, m) → 반사 센서 값 5개(0=흰 바닥, 1=검은 선, 10비트 ADC 양자화)."""
    sig = 0.004                                            # 적외선 점의 퍼짐 [m]
    cover = 0.5 * (_erf((LINE_W / 2 - d) / (sqrt(2) * sig)) + _erf((LINE_W / 2 + d) / (sqrt(2) * sig)))
    raw = np.array(p.sensor_bias) + np.array(p.sensor_gain) * cover + rng.normal(0, p.sensor_noise, 5)
    return np.round(np.clip(raw, 0, 1) * 1023) / 1023

def line_position(s, last=0.0):
    """센서 값 5개 → 선의 좌우 위치 추정 [m] (가중 평균). 선을 놓치면 마지막 방향의 끝값."""
    w = np.clip(s - 0.1, 0, None)
    if w.sum() < 0.15:
        return np.sign(last) * 0.03 if last != 0 else 0.0, False
    return float((w * SENSOR_Y).sum() / w.sum()), True

def motor_torque(V, omega, p, gain):
    """전압 V, 바퀴 각속도 omega → 축 토크 (역기전력·정지 마찰 전압 포함)."""
    if abs(V) <= p.deadzone:
        V_eff = 0.0
    else:
        V_eff = V - np.sign(V) * p.deadzone
    return gain * p.kt * (V_eff - p.kt * omega) / p.R
# %% CODE 05
# ── 5. 로봇 실행기: MuJoCo 한 대 + 모터·센서·지연 모델 = '시뮬레이션 로봇' 한 대 ──
class SimRobot:
    def __init__(self, p=NOMINAL, seed=0, lifted=False):
        self.p, self.lifted = p, lifted            # lifted=True: 받침대에 올려 바퀴만 허공에서 도는 실험
        self.model = mujoco.MjModel.from_xml_string(make_mjcf(p))
        self.data = mujoco.MjData(self.model)
        self.rng = np.random.default_rng(seed)
        self.n_sub = int(round(DT_CTRL / DT_PHYS))
        self.reset()

    def reset(self, s0=0.0):
        mujoco.mj_resetData(self.model, self.data)
        i = int(np.searchsorted(TRACK['s'], s0)) % len(TRACK['s'])
        x, y = TRACK['P'][i]; th = np.arctan2(TRACK['T'][i, 1], TRACK['T'][i, 0])
        self.data.qpos[:7] = [x, y, self.p.wheel_radius, np.cos(th / 2), 0, 0, np.sin(th / 2)]
        if self.lifted:
            self.data.qpos[2] += 0.05
        mujoco.mj_forward(self.model, self.data)
        self.hold = self.data.qpos[:7].copy()
        self.queue = [(0.0, 0.0)] * self.p.latency_steps   # 지연 버퍼
        self.last_e = 0.0

    def pose(self):
        q = self.data.qpos
        th = 2 * np.arctan2(q[6], q[3])
        return q[0], q[1], th

    def wheel_speed(self):
        return self.data.qvel[6], self.data.qvel[7]           # 왼쪽·오른쪽 바퀴 [rad/s]

    def encoder(self, cpr=360):
        """바퀴 엔코더 누적 틱 [왼쪽, 오른쪽] (출력축 한 바퀴 = 360틱). 실제 로봇이 읽을 수 있는 값"""
        return np.floor(self.data.qpos[7:9] * cpr / (2 * np.pi)).astype(int)

    def sensor_points(self):
        x, y, th = self.pose()
        c, s = np.cos(th), np.sin(th)
        sx = self.p.sensor_x
        return np.c_[x + c * sx - s * SENSOR_Y, y + s * sx + c * SENSOR_Y]

    def read(self):
        """센서 5개 값, 실제 선 위치(정답), 트랙 위 진행 번호"""
        idx, d = track_frame(self.sensor_points())
        # 센서마다 선까지 좌우 거리: 센서 i 기준 선의 위치 = d_i (선이 왼쪽이면 +)
        return line_sensor(-d, self.p, self.rng), float(d[2]), int(idx[2])

    def step(self, ul, ur):
        """PWM 듀티 명령(−1~1) → (지연) → 전압 = 듀티 × 배터리 → 모터 토크 → 물리 n_sub번"""
        self.queue.append((float(np.clip(ul, -1, 1)), float(np.clip(ur, -1, 1))))
        ul, ur = self.queue.pop(0)
        Vl, Vr = ul * self.p.v_batt, ur * self.p.v_batt
        for _ in range(self.n_sub):
            wl, wr = self.wheel_speed()
            self.data.ctrl[0] = motor_torque(Vl, wl, self.p, self.p.gain_l)
            self.data.ctrl[1] = motor_torque(Vr, wr, self.p, self.p.gain_r)
            mujoco.mj_step(self.model, self.data)
            if self.lifted:                        # 차체를 붙잡아 둔다
                self.data.qpos[:7] = self.hold; self.data.qvel[:6] = 0

# 액추에이터 ctrlrange(±1 N·m)는 모터 토크를 넉넉히 담는다(정지 토크 ≈ 0.11 N·m)
# %% CODE 06
# ── 6. 제어기와 한 판 실행: PID 라인트레이서 + 기록·평가 지표 ──
class PID:
    def __init__(self, kp=10.0, ki=0.0, kd=0.25, v0=0.5):
        self.kp, self.ki, self.kd, self.v0 = kp, ki, kd, v0
        self.i = 0.0; self.prev = 0.0; self.last = 0.0

    def __call__(self, sensors):
        e, seen = line_position(sensors, self.last)
        self.last = e
        self.i = np.clip(self.i + e * DT_CTRL, -0.02, 0.02)
        u = self.kp * e + self.ki * self.i + self.kd * (e - self.prev) / DT_CTRL
        self.prev = e
        return self.v0 - u, self.v0 + u                       # 듀티. 선이 왼쪽(+)이면 오른쪽 바퀴를 빠르게

def run_episode(robot, ctrl, T=12.0, s0=0.0, lost_at=0.05):
    robot.reset(s0)
    n = int(T / DT_CTRL)
    log = {k: [] for k in ['t', 'x', 'y', 'e_true', 'e_est', 'ul', 'ur', 'wl', 'wr', 'idx']}
    start = None; travelled = 0.0; prev_idx = None; lost = False
    for k in range(n):
        s, e_true, idx = robot.read()
        ul, ur = ctrl(s)
        robot.step(ul, ur)
        if prev_idx is not None:                              # 트랙을 따라 진행한 거리(되감기 포함)
            di = (idx - prev_idx + len(TRACK['s']) // 2) % len(TRACK['s']) - len(TRACK['s']) // 2
            travelled += di * TRACK['length'] / len(TRACK['s'])
        prev_idx = idx
        x, y, _ = robot.pose(); wl, wr = robot.wheel_speed()
        for key, val in zip(log, [k * DT_CTRL, x, y, e_true, ctrl.last if hasattr(ctrl, 'last') else 0.0,
                                  ul, ur, wl, wr, idx]):
            log[key].append(val)
        if abs(e_true) > lost_at:
            lost = True; break
    log = {k: np.array(v) for k, v in log.items()}
    log.update(progress=travelled, lost=lost, mae_mm=1000 * np.mean(np.abs(log['e_true'])),
               laps=travelled / TRACK['length'])
    return log
# %% CODE 07
# ── 7. 가상 실기: 학습자는 이 값을 '모른다'고 가정하는 대역 로봇 (실제 하드웨어 대신) ──
def virtual_real_params():
    """실제 로봇에서 흔히 생기는 차이를 한꺼번에 넣은 값. 시뮬레이터 기본값(NOMINAL)과 비교해 보라."""
    return replace(NOMINAL,
        body_mass=0.31,          # 배터리·배선 때문에 무거움 (+24 %)
        wheel_radius=0.0192,     # 타이어 눌림 (−4 %)
        wheel_friction=0.6,      # 먼지 낀 바닥
        R=12.5,                  # 권선 저항이 데이터시트보다 큼 (모터가 약함)
        damping=6.0e-4,          # 감속기 마찰 3배
        deadzone=0.7,            # 0.7 V 이하는 안 돎
        gain_l=1.0, gain_r=0.92, # 오른쪽 모터가 8 % 약함
        v_batt=7.2,              # 완충한 2셀 리튬이온 (시뮬레이터는 6 V로 가정)
        latency_steps=3,         # 센서→MCU→모터 드라이버 지연 30 ms
        sensor_noise=0.04,
        sensor_gain=(0.85, 1.0, 0.95, 1.1, 0.8),
        sensor_bias=(0.08, 0.03, 0.0, 0.05, 0.10))

def VirtualRealRobot(seed=123, lifted=False):
    return SimRobot(virtual_real_params(), seed=seed, lifted=lifted)
# %% CODE 08
# ── 8. 도메인 랜덤화: 파라미터마다 '있을 법한 범위'를 정하고 매번 새 로봇을 뽑는다 ──
DR_RANGES = {                      # (최솟값, 최댓값) — 데이터시트 허용오차·경험으로 정한다
    'body_mass': (0.22, 0.36), 'wheel_radius': (0.0185, 0.0205), 'wheel_friction': (0.4, 1.2),
    'R': (8.0, 14.0), 'damping': (1e-4, 8e-4), 'deadzone': (0.0, 1.0),
    'gain_l': (0.88, 1.05), 'gain_r': (0.88, 1.05), 'v_batt': (5.6, 7.6),
    'latency_steps': (0, 4), 'sensor_noise': (0.005, 0.06),
}
SENSOR_GAIN_RANGE, SENSOR_BIAS_RANGE = (0.75, 1.15), (0.0, 0.12)

def sample_params(rng, width=1.0, base=NOMINAL):
    """width=1: 위 범위 그대로, 0.5: 기본값 쪽으로 절반 폭, 0: 기본값 그대로"""
    kw = {}
    for k, (lo, hi) in DR_RANGES.items():
        c = getattr(base, k)
        a, b = c + width * (lo - c), c + width * (hi - c)
        kw[k] = int(rng.integers(round(a), round(b) + 1)) if k == 'latency_steps' else float(rng.uniform(a, b))
    g0, g1 = SENSOR_GAIN_RANGE; b0, b1 = SENSOR_BIAS_RANGE
    kw['sensor_gain'] = tuple(rng.uniform(1 + width * (g0 - 1), 1 + width * (g1 - 1), 5).round(3))
    kw['sensor_bias'] = tuple(rng.uniform(0, width * b1, 5).round(3))
    return replace(base, **kw)
# %% CODE 09
# ── 9. 학습 정책: 입력 7개(센서 5 + 직전 듀티 2) → 은닉 8 → 출력 2(좌우 듀티)인 작은 신경망 ──
N_IN, N_HID = 7, 8
N_PARAM = N_IN * N_HID + N_HID + 2 * N_HID + 2              # 가중치·편향 모두 82개

class MLPPolicy:
    def __init__(self, theta):
        i = 0
        self.W1 = theta[i:i + N_IN * N_HID].reshape(N_HID, N_IN); i += N_IN * N_HID
        self.b1 = theta[i:i + N_HID]; i += N_HID
        self.W2 = theta[i:i + 2 * N_HID].reshape(2, N_HID); i += 2 * N_HID
        self.b2 = theta[i:i + 2]
        self.a = np.zeros(2); self.last = 0.0

    def __call__(self, sensors):
        x = np.r_[sensors, self.a]
        h = np.tanh(self.W1 @ x + self.b1)
        self.a = np.tanh(self.W2 @ h + self.b2)                # 듀티 −1 ~ 1
        return self.a

def episode_return(theta, robots, T=8.0):
    """보상 = 진행 거리[m] − 선 이탈 벌점 1 − 0.02 × 평균 선 오차[mm]  (로봇 여러 대면 평균)"""
    total = 0.0
    for i, p in enumerate(robots):
        lg = run_episode(SimRobot(p, seed=i), MLPPolicy(theta), T=T)
        total += lg['progress'] - (1.0 if lg['lost'] else 0.0) - 0.02 * lg['mae_mm']
    return total / len(robots)

def cem(robots_fn, iters=30, pop=24, n_elite=6, seed=0, log=print):
    """교차 엔트로피 방법: 후보를 정규분포에서 뽑고 → 점수 상위만 남겨 → 분포를 다시 맞춘다"""
    rng = np.random.default_rng(seed)
    mu, sd = np.zeros(N_PARAM), np.full(N_PARAM, 0.5)
    history = []
    for it in range(iters):
        robots = robots_fn(it)                                 # 이번 회차에 쓸 로봇들(고정 또는 무작위)
        cand = mu + sd * rng.standard_normal((pop, N_PARAM))
        score = np.array([episode_return(th, robots) for th in cand])
        elite = cand[np.argsort(score)[-n_elite:]]
        mu, sd = elite.mean(0), elite.std(0) + 0.02           # 0.02: 탐색이 너무 일찍 멈추지 않게
        history.append((score.max(), score.mean()))
        if log and (it % 5 == 4 or it == 0):
            log(f'회차 {it + 1:2d}: 최고 {score.max():5.2f}  평균 {score.mean():5.2f}')
    return mu, np.array(history)
