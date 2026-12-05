"""3D matplotlib view of the lamp linkage, with motor sliders and trajectory playback.

Drawing uses lamp.kinematics.forward, so the picture always matches the maths
the robot runs. Sliders show degrees from the CAD pose; everything else is radians.
For the full interactive 3D model see the web linkage viewer.
"""

from __future__ import annotations

import math

import numpy as np

from lamp.config import MOTORS
from lamp.kinematics import LampKinematics
from lamp.linkage import LinkageError

LINKS = [  # (a, b, colour, width)
    ("O", "E", "dimgray", 7),        # fixed strut
    ("M1", "P", "black", 5),         # arm motor crank
    ("P", "R", "silver", 4),         # rod
    ("E", "R", "gray", 5), ("R", "E2", "gray", 5), ("E", "E2", "gray", 5), ("E", "E1", "gray", 5),  # disc plate
    ("E2", "C", "black", 5),         # head motor link
    ("E1", "D", "silver", 4),        # grey bar
    ("D", "C", "lightgray", 6),      # head bracket
    ("H", "M", "orange", 10),        # shade axis
]


def show(kin: LampKinematics, pose=None, target=None, path=None, trajectory=None,
         interval_ms: int = 40, block: bool = True):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.widgets import Slider

    pose = np.asarray(kin.config.neutral_pose if pose is None else pose, dtype=float)
    span = 0.3

    fig = plt.figure(figsize=(9, 8))
    ax = fig.add_subplot(111, projection="3d")
    ax.set_title("OpenBS lamp linkage")
    ax.set_xlim(-span, span); ax.set_ylim(-span, span); ax.set_zlim(0, 2 * span)
    ax.set_xlabel("x forward (m)"); ax.set_ylabel("y left (m)"); ax.set_zlabel("z up (m)")
    ax.set_box_aspect((1, 1, 1))
    ax.plot([0, 0], [0, 0], [0, kin.h0], color="black", linewidth=3)

    lines = [ax.plot([], [], [], color=c, linewidth=w, solid_capstyle="round")[0] for _, _, c, w in LINKS]
    (beam,) = ax.plot([], [], [], color="gold", linestyle=":", linewidth=2)
    status = fig.text(0.02, 0.96, "", color="crimson")

    if target is not None:
        ax.scatter(*[[v] for v in target], color="green", marker="*", s=200, label="target")
    if path is not None:
        p = np.asarray(path)
        ax.plot(p[:, 0], p[:, 1], p[:, 2], "--", color="green", linewidth=1.5, label="shade path")
    if target is not None or path is not None:
        ax.legend()

    fig.subplots_adjust(bottom=0.24)
    sliders = []
    for i, name in enumerate(MOTORS):
        m = kin.config.motor(name)
        s_ax = fig.add_axes([0.20, 0.15 - 0.05 * i, 0.65, 0.03])
        sliders.append(Slider(s_ax, name, math.degrees(m.min), math.degrees(m.max), valinit=math.degrees(pose[i])))

    def draw(q):
        try:
            st = kin.forward(q)
        except LinkageError as e:
            status.set_text(str(e))
            fig.canvas.draw_idle()
            return
        status.set_text("")
        for line, (a, b, _, _) in zip(lines, LINKS):
            pa, pb = st.points[a], st.points[b]
            line.set_data_3d([pa[0], pb[0]], [pa[1], pb[1]], [pa[2], pb[2]])
        o, d = st.head, st.look_direction
        t = -o[2] / d[2] if d[2] < -1e-3 else span
        end = o + d * t
        beam.set_data_3d([o[0], end[0]], [o[1], end[1]], [o[2], end[2]])
        fig.canvas.draw_idle()

    playing = {"on": False}

    def on_slider(_):
        if not playing["on"]:
            draw(np.radians([s.val for s in sliders]))

    for s in sliders:
        s.on_changed(on_slider)
    draw(pose)

    anim = None
    if trajectory is not None and len(trajectory):
        traj = np.asarray(trajectory)

        def step(k):
            playing["on"] = True
            for s, v in zip(sliders, np.degrees(traj[k])):
                s.set_val(v)
            draw(traj[k])
            playing["on"] = False
            return lines

        anim = FuncAnimation(fig, step, frames=len(traj), interval=interval_ms, repeat=False, blit=False)

    fig._openbs_anim = anim  # keep a reference or matplotlib drops the animation
    plt.show(block=block)
    return fig
