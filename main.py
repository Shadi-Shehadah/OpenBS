
from control.lamp import Lamp
from control.trajectory import plan_cartesian_trajectory
from simulation.lamp_sim import launch_simulation


def main():

    # Create our lamp
    my_lamp = Lamp()

    print("Initial position:")
    print(my_lamp.get_end_effector_position())

    # Define destination in 3D space
    # target = (1.5227, 0.5542, 1.7330)

    target = (1.8,0.5542,1)

    # Generate trajectory
    path, joint_trajectory = plan_cartesian_trajectory(
        my_lamp,
        target,
        steps=100
    )

    print("\nTrajectory generated!")
    print("Number of points:", len(path))

    print("\nStarting point:", path[0])
    print("Destination:", path[-1])

    print("\nFinal joint angles:", joint_trajectory[-1])
    print("Opening simulation window...")

    # Start animation
    launch_simulation(
        *joint_trajectory[0],
        target=target,
        trajectory=joint_trajectory,
        path=path
    )


if __name__ == "__main__":
    main()
