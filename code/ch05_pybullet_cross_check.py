# 5장 — 두 번째 시뮬레이터로 교차 검증: PyBullet로 같은 로봇 만들기 (Sim-to-Sim)
# %% CODE 01
# 같은 RobotParams 로 PyBullet 용 URDF(로봇 설명 파일)를 만든다
from s2r_lib import *
import pybullet as pb
import tempfile, os

def make_urdf(p=NOMINAL):
    r, hw, h = p.wheel_radius, p.track_width / 2, 0.01
    iw = 0.02 * (3 * r * r + h * h) / 12
    iyy = 0.02 * r * r / 2 + p.armature          # PyBullet에는 armature가 없어 바퀴 관성에 더한다
    wheel = lambda name, y: f"""
  <link name="{name}">
    <inertial><mass value="0.02"/><inertia ixx="{iw}" iyy="{iyy}" izz="{iw}" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin rpy="1.5708 0 0"/><geometry><cylinder radius="{r}" length="{h}"/></geometry></collision>
  </link>
  <joint name="j_{name}" type="continuous"><parent link="chassis"/><child link="{name}"/>
    <origin xyz="0 {y} 0"/><axis xyz="0 1 0"/></joint>"""
    m = p.body_mass                              # 기판(60 %)+배터리(40 %)를 무게 중심 한 곳의 상자로 근사
    return f"""<?xml version="1.0"?>
<robot name="line_robot">
  <link name="chassis">
    <inertial><origin xyz="0.034 0 0.0072"/><mass value="{m}"/>
      <inertia ixx="{m*(0.08**2+0.02**2)/12}" iyy="{m*(0.1**2+0.02**2)/12}" izz="{m*(0.1**2+0.08**2)/12}" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0.02 0 0.012"/><geometry><box size="0.1 0.08 0.012"/></geometry></collision>
    <collision><origin xyz="0.055 0 0"/><geometry><box size="0.03 0.05 0.012"/></geometry></collision>
  </link>{wheel('wheel_l', hw)}{wheel('wheel_r', -hw)}
  <link name="caster">
    <inertial><mass value="0.005"/><inertia ixx="1e-7" iyy="1e-7" izz="1e-7" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><sphere radius="{r/2}"/></geometry></collision>
  </link>
  <joint name="j_caster" type="fixed"><parent link="chassis"/><child link="caster"/><origin xyz="0.07 0 {-r/2}"/></joint>
</robot>"""

print(make_urdf()[:420], '...')
# %% CODE 02
# SimRobot 과 똑같은 함수 이름(reset·pose·wheel_speed·step)을 가진 PyBullet 로봇.
# 센서 계산(read)과 주행(run_episode)은 그대로 다시 쓴다.
class PBRobot(SimRobot):
    def __init__(self, p=NOMINAL, seed=0):
        self.p, self.rng = p, np.random.default_rng(seed)
        self.n_sub = int(round(DT_CTRL / DT_PHYS))
        self.cid = pb.connect(pb.DIRECT)                       # 화면 없이 계산만
        pb.setGravity(0, 0, -9.81, physicsClientId=self.cid)
        pb.setTimeStep(DT_PHYS, physicsClientId=self.cid)
        path = os.path.join(tempfile.mkdtemp(), 'line_robot.urdf')
        open(path, 'w').write(make_urdf(p))
        plane = pb.createCollisionShape(pb.GEOM_PLANE, physicsClientId=self.cid)
        self.floor = pb.createMultiBody(0, plane, physicsClientId=self.cid)
        self.body = pb.loadURDF(path, [0, 0, p.wheel_radius], physicsClientId=self.cid)
        c = dict(physicsClientId=self.cid)
        pb.changeDynamics(self.floor, -1, lateralFriction=1.0, **c)
        for j in (0, 1):                                       # 바퀴: 마찰 지정, 기본 속도 모터 끄기
            pb.changeDynamics(self.body, j, lateralFriction=p.wheel_friction, linearDamping=0, angularDamping=0, **c)
            pb.setJointMotorControl2(self.body, j, pb.VELOCITY_CONTROL, force=0, **c)
        pb.changeDynamics(self.body, 2, lateralFriction=0, rollingFriction=0, spinningFriction=0, **c)  # 캐스터
        pb.changeDynamics(self.body, -1, linearDamping=0, angularDamping=0, **c)
        self.reset()

    def reset(self, s0=0.0):
        i = int(np.searchsorted(TRACK['s'], s0)) % len(TRACK['s'])
        x, y = TRACK['P'][i]; th = np.arctan2(TRACK['T'][i, 1], TRACK['T'][i, 0])
        c = dict(physicsClientId=self.cid)
        pb.resetBasePositionAndOrientation(self.body, [x, y, self.p.wheel_radius],
                                           pb.getQuaternionFromEuler([0, 0, th]), **c)
        pb.resetBaseVelocity(self.body, [0, 0, 0], [0, 0, 0], **c)
        for j in (0, 1):
            pb.resetJointState(self.body, j, 0, 0, **c)
        self.queue = [(0.0, 0.0)] * self.p.latency_steps

    def pose(self):
        pos, q = pb.getBasePositionAndOrientation(self.body, physicsClientId=self.cid)
        return pos[0], pos[1], pb.getEulerFromQuaternion(q)[2]

    def wheel_speed(self):
        return tuple(pb.getJointState(self.body, j, physicsClientId=self.cid)[1] for j in (0, 1))

    def step(self, ul, ur):
        self.queue.append((float(np.clip(ul, -1, 1)), float(np.clip(ur, -1, 1))))
        ul, ur = self.queue.pop(0)
        for _ in range(self.n_sub):
            wl, wr = self.wheel_speed()
            tl = motor_torque(ul * self.p.v_batt, wl, self.p, self.p.gain_l) - self.p.damping * wl   # 축 마찰은 직접
            tr = motor_torque(ur * self.p.v_batt, wr, self.p, self.p.gain_r) - self.p.damping * wr
            pb.setJointMotorControlArray(self.body, [0, 1], pb.TORQUE_CONTROL, forces=[tl, tr], physicsClientId=self.cid)
            pb.stepSimulation(physicsClientId=self.cid)

pbr = PBRobot()
print('PyBullet 관절 수:', pb.getNumJoints(pbr.body, physicsClientId=pbr.cid),
      ' 출발 자세:', np.round(pbr.pose(), 3))
# %% CODE 03
# 열린 루프 비교: 같은 듀티 순서(직진 → 왼쪽 굽이 → 직진)를 두 시뮬레이터에 넣는다
plan = [(0.5, 0.5)] * 100 + [(0.3, 0.7)] * 100 + [(0.6, 0.6)] * 100       # 각 1초
def open_loop(robot):
    robot.reset(); out = []
    for ul, ur in plan:
        robot.step(ul, ur)
        out.append((*robot.pose(), *robot.wheel_speed()))
    return np.array(out)

A = open_loop(SimRobot()); B = open_loop(PBRobot())
for name, k in [('직진 끝(1 s)', 99), ('굽이 끝(2 s)', 199), ('마지막(3 s)', 299)]:
    print(f'{name}: 바퀴 속도 MuJoCo {A[k, 3]:5.2f}/{A[k, 4]:5.2f}  PyBullet {B[k, 3]:5.2f}/{B[k, 4]:5.2f} rad/s   '
          f'위치 차이 {1000 * np.hypot(A[k, 0] - B[k, 0], A[k, 1] - B[k, 1]):5.1f} mm')
print('3초 뒤 방향 차이 = %.1f°' % np.degrees(np.angle(np.exp(1j * (A[-1, 2] - B[-1, 2])))))
# %% CODE 04
# 닫힌 루프 비교: 4장에서 고른 PID와 그보다 '아슬아슬한' PID를 두 시뮬레이터에서 돌린다
def report(name, lg):
    print(f'{name:<28} 진행 {lg["progress"]:5.2f} m  평균 오차 {lg["mae_mm"]:5.1f} mm  이탈 {"예" if lg["lost"] else "-"}')

for g in [dict(kp=40, kd=0.0, v0=0.9), dict(kp=10, kd=0.25, v0=0.8), dict(kp=6, kd=0.0, v0=0.6)]:
    tag = f"kp={g['kp']}, kd={g['kd']}, v0={g['v0']}"
    report('MuJoCo   ' + tag, run_episode(SimRobot(), PID(**g), T=12))
    report('PyBullet ' + tag, run_episode(PBRobot(), PID(**g), T=12))
# %% CODE 05
import matplotlib.pyplot as plt
la = run_episode(SimRobot(), PID(kp=10, kd=0.25, v0=0.8), T=12)
lb = run_episode(PBRobot(), PID(kp=10, kd=0.25, v0=0.8), T=12)
fig, ax = plt.subplots(1, 2, figsize=(9.2, 3.6))
ax[0].plot(A[:, 0] - A[0, 0], A[:, 1] - A[0, 1], color='#4635B1', lw=2, label='MuJoCo')
ax[0].plot(B[:, 0] - B[0, 0], B[:, 1] - B[0, 1], '--', color='#EDAE49', lw=2, label='PyBullet')
ax[0].set_aspect('equal'); ax[0].grid(alpha=0.3); ax[0].legend(fontsize=8); ax[0].set_title('열린 루프 (같은 듀티 순서)')
ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]')
ax[1].plot(la['t'], la['e_true'] * 1000, color='#4635B1', lw=1, label='MuJoCo')
ax[1].plot(lb['t'], lb['e_true'] * 1000, color='#EDAE49', lw=1, label='PyBullet')
ax[1].set_xlabel('시간 [s]'); ax[1].set_ylabel('선 오차 [mm]'); ax[1].grid(alpha=0.3); ax[1].legend(fontsize=8)
ax[1].set_title('닫힌 루프 (kp=10, kd=0.25, v0=0.8)')
plt.tight_layout(); plt.show()
