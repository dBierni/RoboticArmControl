import sys
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np

controller = "pd"

if len(sys.argv) > 1:
    controller = sys.argv[1]

input_file = f"../data/{controller}.csv"

df = pd.read_csv(input_file)

q1 = df["q1"].values
q2 = df["q2"].values

# Must match C++ model
l1 = 1.0
l2 = 0.8

stride = 20

q1_anim = q1[::stride]
q2_anim = q2[::stride]

fig, ax = plt.subplots(figsize=(6, 6))

reach = l1 + l2 + 0.2

ax.set_xlim(-reach, reach)
ax.set_ylim(-reach, reach)
ax.set_aspect("equal")
ax.grid(True)
ax.set_title(f"Two-Link Arm Simulation ({controller.upper()})")
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")

arm_line, = ax.plot([], [], "o-", linewidth=3, markersize=8)
trace_line, = ax.plot([], [], linewidth=1)

trace_x = []
trace_y = []


def forward_kinematics(q1_val, q2_val):
    x0, y0 = 0.0, 0.0

    x1 = l1 * np.cos(q1_val)
    y1 = l1 * np.sin(q1_val)

    x2 = x1 + l2 * np.cos(q1_val + q2_val)
    y2 = y1 + l2 * np.sin(q1_val + q2_val)

    return [x0, x1, x2], [y0, y1, y2]


def init():
    arm_line.set_data([], [])
    trace_line.set_data([], [])
    return arm_line, trace_line


def update(frame):
    xs, ys = forward_kinematics(q1_anim[frame], q2_anim[frame])

    arm_line.set_data(xs, ys)

    trace_x.append(xs[-1])
    trace_y.append(ys[-1])

    trace_line.set_data(trace_x, trace_y)

    return arm_line, trace_line


anim = FuncAnimation(
    fig,
    update,
    frames=len(q1_anim),
    init_func=init,
    blit=True,
    interval=40
)

output_file = f"../data/{controller}_two_link_arm.gif"
anim.save(output_file, writer=PillowWriter(fps=25))

print(f"Saved {output_file}")