import math

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32
from sensor_msgs.msg import JointState

from control.lamp import Lamp


class LampControllerNode(Node):

    def __init__(self):
        super().__init__('lamp_controller')

        self.lamp = Lamp()

        self.subscription = self.create_subscription(
            Float32,
            '/finger_angle',
            self.finger_callback,
            10
        )

        self.publisher = self.create_publisher(
            JointState,
            '/joint_commands',
            10
        )

        self.get_logger().info('Lamp controller started!')

    def finger_callback(self, msg):

        finger_angle = float(msg.data)

        head_angle = max(-45.0, min(45.0, finger_angle))

        self.lamp.move(
            yaw=0.0,
            shoulder=0.0,
            head=head_angle
        )

        yaw, shoulder, head = self.lamp.get_position()

        joint_msg = JointState()

        joint_msg.header.stamp = self.get_clock().now().to_msg()

        joint_msg.name = [
            'base_yaw_joint',
            'shoulder_pitch_joint',
            'head_pitch_joint'
        ]

        joint_msg.position = [
            math.radians(yaw),
            math.radians(shoulder),
            math.radians(head)
        ]

        self.publisher.publish(joint_msg)

        self.get_logger().info(
            f'Finger: {finger_angle:.1f} deg | '
            f'Head: {head:.1f} deg'
        )


def main(args=None):

    rclpy.init(args=args)

    node = LampControllerNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
