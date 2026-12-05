
import math
from control.joints import Joint


class Lamp:

    # Physical dimensions (metres, for now)
    BASE_HEIGHT = 0.6
    ARM_LENGTH = 1.5
    HEAD_LENGTH = 0.5

    def __init__(self):

        self.base = Joint("Base Yaw", -180, 180)

        self.shoulder = Joint(
            "Shoulder Pitch", -90, 90
        )

        self.head = Joint(
            "Head Pitch", -90,90
        )

    # Update the three joint angles
    def move(self, yaw, shoulder, head):

        self.base.set_angle(yaw)
        self.shoulder.set_angle(shoulder)
        self.head.set_angle(head)

    # Return current joint angles
    def get_position(self):

        return (
            self.base.get_angle(),
            self.shoulder.get_angle(),
            self.head.get_angle()
        )

    # Return the lamp to its initial configuration
    def reset(self):

        self.move(0, 0, 0)

    # INVERSE KINEMATICS
    def move_to(self, x, y, z):

        # 1. Calculate base rotation
        yaw = math.atan2(y, x)

        # 2. Transform the target into a 2D plane
        r = math.sqrt(x**2 + y**2)

        h = z - self.BASE_HEIGHT

        L1 = self.ARM_LENGTH
        L2 = self.HEAD_LENGTH

        # 3. Calculate cosine of the head joint angle
        cos_head = (
            r**2 + h**2 - L1**2 - L2**2
        ) / (2 * L1 * L2)

        # 4. Check geometric reachability
        if cos_head < -1 - 1e-9 or cos_head > 1 + 1e-9:

            raise ValueError(
                "Target is outside the reachable workspace"
            )

        cos_head = max(-1, min(1, cos_head))

        # 5. Calculate the two possible configurations
        solutions = []

        for sign in [1, -1]:

            head = sign * math.acos(cos_head)

            shoulder = (
                math.atan2(h, r)
                - math.atan2(
                    L2 * math.sin(head),
                    L1 + L2 * math.cos(head)
                )
            )

            solutions.append((
                math.degrees(yaw),
                math.degrees(shoulder),
                math.degrees(head)
            ))

        # 6. Filter solutions using joint limits
        valid_solutions = []

        for angles in solutions:

            yaw_deg, shoulder_deg, head_deg = angles

            if (
                self.base.min_angle <= yaw_deg <= self.base.max_angle
                and self.shoulder.min_angle <= shoulder_deg <= self.shoulder.max_angle
                and self.head.min_angle <= head_deg <= self.head.max_angle
            ):

                valid_solutions.append(angles)

        if not valid_solutions:

            raise ValueError(
                "Target is unreachable within joint limits"
            )

        # 7. Select the solution closest to current configuration
        current = self.get_position()

        best = min(
            valid_solutions,
            key=lambda angles: sum(
                abs(a - b) for a, b in zip(angles, current)
            )
        )

        # 8. Update the joints
        self.move(*best)

        return self.get_position()

    
    def get_end_effector_position(self):

        # Read current joint angles
        yaw, shoulder, head = self.get_position()

        # Convert degrees to radians
        yaw = math.radians(yaw)
        shoulder = math.radians(shoulder)
        head = math.radians(head)

        L1 = self.ARM_LENGTH
        L2 = self.HEAD_LENGTH

        # End of first link
        ex = L1 * math.cos(shoulder) * math.cos(yaw)
        ey = L1 * math.cos(shoulder) * math.sin(yaw)
        ez = self.BASE_HEIGHT + L1 * math.sin(shoulder)

        # End of second link
        total_pitch = shoulder + head

        hx = ex + L2 * math.cos(total_pitch) * math.cos(yaw)
        hy = ey + L2 * math.cos(total_pitch) * math.sin(yaw)
        hz = ez + L2 * math.sin(total_pitch)

        return (hx, hy, hz)

    def move_to_orientation(self, finger_angle):

        # Keep the base facing forward
        yaw = 0

        # Keep the main arm horizontal
        shoulder = 0

        # Tilt the lamp head according to finger orientation
        head = finger_angle

        # Apply joint limits and update the lamp
        self.move(yaw, shoulder, head)

        return self.get_position()