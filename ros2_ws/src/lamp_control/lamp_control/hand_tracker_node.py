
import cv2
import mediapipe as mp
import rclpy

from rclpy.node import Node
from std_msgs.msg import Float32

from vision.hand_orientation import calculate_finger_orientation


class HandTrackerNode(Node):

    def __init__(self):
        super().__init__('hand_tracker')

        # ROS publisher
        self.publisher = self.create_publisher(
            Float32,
            '/finger_angle',
            10
        )

        # MediaPipe initialization
        self.mp_hands = mp.solutions.hands
        self.mp_drawing = mp.solutions.drawing_utils

        self.hands = self.mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=0.6,
            min_tracking_confidence=0.6
        )

        # Read video from Windows
        video_path = (
            '/mnt/c/Users/birdi/openbs/videos/Vid_1.mp4'
        )

        self.cap = cv2.VideoCapture(video_path)

        if not self.cap.isOpened():
            raise RuntimeError(f'Cannot open video: {video_path}')

        # Process approximately 30 frames per second
        self.timer = self.create_timer(1.0 / 30.0, self.process_frame)

        self.get_logger().info('Hand tracker started!')

    def process_frame(self):

        ret, frame = self.cap.read()

        if not ret:
            self.get_logger().info('Video finished.')
            self.timer.cancel()
            self.cap.release()
            cv2.destroyAllWindows()
            rclpy.shutdown()
            return

        # Convert BGR to RGB
        rgb_frame = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2RGB
        )

        # Detect hand
        results = self.hands.process(rgb_frame)

        if results.multi_hand_landmarks:

            for hand_landmarks in results.multi_hand_landmarks:

                # Calculate finger angle
                angle = calculate_finger_orientation(
                    hand_landmarks
                )

                # Publish angle
                msg = Float32()
                msg.data = float(angle)

                self.publisher.publish(msg)

                # Draw hand landmarks
                self.mp_drawing.draw_landmarks(
                    frame,
                    hand_landmarks,
                    self.mp_hands.HAND_CONNECTIONS
                )

                self.get_logger().info(
                    f'Finger angle: {angle:.2f} degrees'
                )

        # Display video
        cv2.imshow('Hand Tracking', frame)
        cv2.waitKey(1)

    def destroy_node(self):

        if self.cap.isOpened():
            self.cap.release()

        self.hands.close()
        cv2.destroyAllWindows()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = HandTrackerNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
