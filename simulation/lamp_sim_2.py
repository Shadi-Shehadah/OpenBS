
import matplotlib
matplotlib.use("TkAgg")

import matplotlib.pyplot as plt
from matplotlib.widgets import Slider
from matplotlib.animation import FuncAnimation
import numpy as np


# Dimensions of our virtual lamp (arbitrary units)
BASE_HEIGHT = 0.6
ARM_LENGTH = 1.5
HEAD_LENGTH = 0.5


def calculate_position(yaw, shoulder, head):

    # Convert degrees into radians
    yaw = np.radians(yaw)
    shoulder = np.radians(shoulder)
    head = np.radians(head)

    # Shoulder position
    sx, sy, sz = 0, 0, BASE_HEIGHT

    # End of the arm
    ex = ARM_LENGTH * np.cos(shoulder) * np.cos(yaw)
    ey = ARM_LENGTH * np.cos(shoulder) * np.sin(yaw)
    ez = BASE_HEIGHT + ARM_LENGTH * np.sin(shoulder)

    # Direction of the lamp head
    total_pitch = shoulder + head

    hx = ex + HEAD_LENGTH * np.cos(total_pitch) * np.cos(yaw)
    hy = ey + HEAD_LENGTH * np.cos(total_pitch) * np.sin(yaw)
    hz = ez + HEAD_LENGTH * np.sin(total_pitch)

    return (sx, sy, sz), (ex, ey, ez), (hx, hy, hz)


def launch_simulation(
    yaw=0,
    shoulder=0,
    head_angle=0,
    target=None,
    trajectory=None,
    path=None):
    print("1. Entered launch_simulation")
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection="3d")

    ax.set_title("Pixar Robotic Lamp - Simulation")

    ax.set_xlim(-2.5, 2.5)
    ax.set_ylim(-2.5, 2.5)
    ax.set_zlim(0, 3)

    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.set_zlabel("Z")

    ax.set_box_aspect((1, 1, 1))

    # Draw the fixed base
    ax.plot([0, 0], [0, 0], [0, BASE_HEIGHT],
            color="black", linewidth=8)

    # Initial position
    p1, p2, p3 = calculate_position(
    yaw, shoulder, head_angle)

    arm, = ax.plot(
        [p1[0], p2[0]],
        [p1[1], p2[1]],
        [p1[2], p2[2]],
        linewidth=8,
        color="royalblue"
    )

    head, = ax.plot(
        [p2[0], p3[0]],
        [p2[1], p3[1]],
        [p2[2], p3[2]],
        linewidth=12,
        color="orange"
    )

    joints = ax.scatter(
        [p1[0], p2[0], p3[0]],
        [p1[1], p2[1], p3[1]],
        [p1[2], p2[2], p3[2]],
        color="red",
        s=70
    )
        #######################
    if target is not None:

        ax.scatter(
            [target[0]],
            [target[1]],
            [target[2]],
            color="green",
            marker="*",
            s=200,
            label="Target"
        )

        ax.legend()
    #######################

    # Create sliders
    plt.subplots_adjust(bottom=0.30)

    ax_yaw = plt.axes([0.20, 0.20, 0.65, 0.03])
    ax_shoulder = plt.axes([0.20, 0.14, 0.65, 0.03])
    ax_head = plt.axes([0.20, 0.08, 0.65, 0.03])

    yaw_slider = Slider(
    ax_yaw, "Base Yaw", -90, 90, valinit=yaw
    )

    shoulder_slider = Slider(
        ax_shoulder, "Shoulder", -45, 60, valinit=shoulder
    )

    head_slider = Slider(
        ax_head, "Head Pitch", -45, 45, valinit=head_angle
    )


    ##############
    def draw_pose(yaw, shoulder, head_angle):

        p1, p2, p3 = calculate_position(
            yaw, shoulder, head_angle
        )

        arm.set_data_3d(
            [p1[0], p2[0]],
            [p1[1], p2[1]],
            [p1[2], p2[2]]
        )

        head.set_data_3d(
            [p2[0], p3[0]],
            [p2[1], p3[1]],
            [p2[2], p3[2]]
        )

        joints._offsets3d = (
            [p1[0], p2[0], p3[0]],
            [p1[1], p2[1], p3[1]],
            [p1[2], p2[2], p3[2]]
        )

        fig.canvas.draw_idle()

    # Manual slider control
    def update(value):

        draw_pose(
            yaw_slider.val,
            shoulder_slider.val,
            head_slider.val
        )

        yaw_slider.on_changed(update)
        shoulder_slider.on_changed(update)
        head_slider.on_changed(update)

        # Draw the planned Cartesian path
        if path is not None:

            ax.plot(
                [p[0] for p in path],
                [p[1] for p in path],
                [p[2] for p in path],
                linestyle="--",
                color="green",
                linewidth=2,
                label="Planned trajectory"
            )

        # Mark the destination
        # if target is not None:

        #     ax.scatter(
        #         [target[0]],
        #         [target[1]],
        #         [target[2]],
        #         color="red",
        #         marker="*",
        #         s=200,
        #         label="Destination"
        #     )

          # Animate the planned joint angles
        animation = None
        if trajectory is not None:

            def animate(frame):

                yaw, shoulder, head_angle = trajectory[frame]

                draw_pose(yaw, shoulder, head_angle)

                yaw_slider.set_val(yaw)
                shoulder_slider.set_val(shoulder)
                head_slider.set_val(head_angle)

                return arm, head, joints
            print("2. Creating animation")

            animation = FuncAnimation(
                fig,
                animate,
                frames=len(trajectory),
                interval=50,
                repeat=False,
                blit=False
            )

        plt.show()

        if path is not None or target is not None:
            ax.legend()

        # Animate the planned joint angles
        if trajectory is not None:

            def animate(frame):

                yaw, shoulder, head_angle = trajectory[frame]

                yaw_slider.set_val(yaw)
                shoulder_slider.set_val(shoulder)
                head_slider.set_val(head_angle)

                return arm, head, joints

            animation = FuncAnimation(
                fig,
                animate,
                frames=len(trajectory),
                interval=30,
                repeat=False,
                blit=False
            )

        print("3. Opening Matplotlib window")
        plt.show()



    # def update(value):

    #     yaw = yaw_slider.val
    #     shoulder = shoulder_slider.val
    #     head_angle = head_slider.val

    #     p1, p2, p3 = calculate_position(
    #         yaw, shoulder, head_angle
    #     )

    #     arm.set_data_3d(
    #         [p1[0], p2[0]],
    #         [p1[1], p2[1]],
    #         [p1[2], p2[2]]
    #     )

    #     head.set_data_3d(
    #         [p2[0], p3[0]],
    #         [p2[1], p3[1]],
    #         [p2[2], p3[2]]
    #     )

    #     joints._offsets3d = (
    #         [p1[0], p2[0], p3[0]],
    #         [p1[1], p2[1], p3[1]],
    #         [p1[2], p2[2], p3[2]]
    #     )

    #     fig.canvas.draw_idle()

    # yaw_slider.on_changed(update)
    # shoulder_slider.on_changed(update)
    # head_slider.on_changed(update)

    # plt.show()

