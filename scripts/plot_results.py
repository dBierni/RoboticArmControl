import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("../data/simulation.csv")

t = df["t"]

q1 = df["q1"]
q2 = df["q2"]
dq1 = df["dq1"]
dq2 = df["dq2"]

x = df["x"]
y = df["y"]

tau1 = df["tau1"]
tau2 = df["tau2"]

# -----------------------------
# Joint angles
# -----------------------------
plt.figure(figsize=(10, 5))
plt.plot(t, q1, label="q1")
plt.plot(t, q2, label="q2")
plt.title("Joint Angles")
plt.xlabel("Time [s]")
plt.ylabel("Angle [rad]")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("../data/joint_angles.png", dpi=200)

# -----------------------------
# Joint velocities
# -----------------------------
plt.figure(figsize=(10, 5))
plt.plot(t, dq1, label="dq1")
plt.plot(t, dq2, label="dq2")
plt.title("Joint Velocities")
plt.xlabel("Time [s]")
plt.ylabel("Angular velocity [rad/s]")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("../data/joint_velocities.png", dpi=200)

# -----------------------------
# End-effector position over time
# -----------------------------
plt.figure(figsize=(10, 5))
plt.plot(t, x, label="x")
plt.plot(t, y, label="y")
plt.title("End-Effector Position")
plt.xlabel("Time [s]")
plt.ylabel("Position [m]")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("../data/ee_position.png", dpi=200)

# -----------------------------
# End-effector trajectory
# -----------------------------
plt.figure(figsize=(6, 6))
plt.plot(x, y, label="trajectory")
plt.scatter([x.iloc[0]], [y.iloc[0]], label="start")
plt.scatter([x.iloc[-1]], [y.iloc[-1]], label="end")
plt.title("End-Effector Trajectory")
plt.xlabel("x [m]")
plt.ylabel("y [m]")
plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("../data/ee_trajectory.png", dpi=200)

# -----------------------------
# Joint torques
# -----------------------------
plt.figure(figsize=(10, 5))
plt.plot(t, tau1, label="tau1")
plt.plot(t, tau2, label="tau2")
plt.title("Joint Torques")
plt.xlabel("Time [s]")
plt.ylabel("Torque [Nm]")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("../data/joint_torques.png", dpi=200)

print("Saved:")
print("../data/joint_angles.png")
print("../data/joint_velocities.png")
print("../data/ee_position.png")
print("../data/ee_trajectory.png")
print("../data/joint_torques.png")