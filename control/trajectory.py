
def plan_cartesian_trajectory(lamp, target, steps=100):

    # 1. Save initial joint angles
    start_angles = lamp.get_position()

    # 2. Calculate the initial end-effector position
    start_position = lamp.get_end_effector_position()

    # 3. Calculate final joint angles using inverse kinematics
    final_angles = lamp.move_to(*target)

    # 4. Restore the initial configuration
    lamp.move(*start_angles)

    path = []
    joint_trajectory = []

    # 5. Generate intermediate joint configurations
    for i in range(steps + 1):

        t = i / steps

        # Smooth acceleration and deceleration
        s = 3 * t**2 - 2 * t**3

        # Interpolate all three joint angles
        angles = tuple(
            start_angles[j] +
            s * (final_angles[j] - start_angles[j])
            for j in range(3)
        )

        # Update the lamp model
        lamp.move(*angles)

        # Calculate actual end-effector position
        position = lamp.get_end_effector_position()

        # Store trajectory
        joint_trajectory.append(angles)
        path.append(position)

    # 6. Restore starting configuration
    lamp.move(*start_angles)

    return path, joint_trajectory
