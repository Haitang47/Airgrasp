import math
import numpy as np
import matplotlib.pyplot as plt

# ===== 上面定义的类和函数放在这里 =====
def normalize_angle(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class VelocityCommandPID:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.target_angle = 0.0
        self.target_velocity = 0.0
        self.current_angle = 0.0
        self.current_velocity = 0.0

        self.integral = 0.0

    def update_params(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd

    def set_target(self, angle, velocity):
        self.target_angle = angle
        self.target_velocity = velocity

    def set_current(self, angle, velocity):
        self.current_angle = angle
        self.current_velocity = velocity

    def reset_integral(self):
        self.integral = 0.0

    def compute_command(self, dt):
        if dt <= 0.0:
            return 0.0
        position_error = normalize_angle(self.target_angle - self.current_angle)
        velocity_error = self.target_velocity - self.current_velocity
        self.integral += position_error * dt
        command = (
            self.kp * position_error +
            self.ki * self.integral +
            self.kd * velocity_error
        )
        print(f"Pos error: {position_error:.4f}, Vel error: {velocity_error:.4f}, Command: {command:.4f}, Integral: {self.integral:.4f}")
        return command


# ===== 仿真参数 =====
dt = 0.01          # 仿真步长 (s)
T = 5.0            # 总时间 (s)
N = int(T / dt)

# 目标
target_angle = math.radians(90.0)  # 90 度
target_velocity = 0.0

# 初始状态
angle0 = 0.0
vel0 = 0.0

# 简单一阶惯性时间常数
tau = 0.2

# 不同的 PID 参数组
pid_param_sets = [
    (5.0, 0.0, 0.0, "P only (Kp=5, Ki=0, Kd=0)"),
    (10.0, 0.5, 0.0, "PI (Kp=10, Ki=0.5, Kd=0)"),
    (8.0, 0.1, 0.5, "PID (Kp=8, Ki=0.1, Kd=0.5)"),
]

time = np.linspace(0, T, N)

plt.figure(figsize=(10, 6))

# 角度跟踪曲线
plt.subplot(2, 1, 1)
for kp, ki, kd, label in pid_param_sets:
    pid = VelocityCommandPID(kp, ki, kd)
    pid.set_target(target_angle, target_velocity)
    pid.reset_integral()

    angle = angle0
    vel = vel0

    angle_traj = []
    vel_traj = []

    for i in range(N):
        # 更新当前状态
        pid.set_current(angle, vel)
        # 计算速度指令
        command = pid.compute_command(dt)

        # 一阶惯性系统: dv/dt = (command - v)/tau
        vel += (command - vel) * dt / tau
        angle += vel * dt

        angle_traj.append(angle)
        vel_traj.append(vel)

    angle_traj = np.array(angle_traj)
    vel_traj = np.array(vel_traj)

    plt.plot(time, angle_traj, label=label)

plt.axhline(target_angle, linestyle="--")
plt.ylabel("Angle (rad)")
plt.title("Angle Tracking for Different PID Parameters")
plt.legend()
plt.grid(True)

# 速度跟踪曲线
plt.subplot(2, 1, 2)
for kp, ki, kd, label in pid_param_sets:
    pid = VelocityCommandPID(kp, ki, kd)
    pid.set_target(target_angle, target_velocity)
    pid.reset_integral()

    angle = angle0
    vel = vel0

    vel_traj = []

    for i in range(N):
        pid.set_current(angle, vel)
        command = pid.compute_command(dt)

        vel += (command - vel) * dt / tau
        angle += vel * dt

        vel_traj.append(vel)

    vel_traj = np.array(vel_traj)
    plt.plot(time, vel_traj, label=label)

plt.axhline(target_velocity, linestyle="--")
plt.xlabel("Time (s)")
plt.ylabel("Velocity (rad/s)")
plt.title("Velocity Response for Different PID Parameters")
plt.legend()
plt.grid(True)

plt.tight_layout()
plt.show()
