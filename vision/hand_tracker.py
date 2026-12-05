
import cv2
import mediapipe as mp
import numpy as np
from control.lamp import Lamp
from vision.hand_orientation import calculate_finger_orientation


# ============================================================
# 1. INITIALIZE MEDIAPIPE
# ============================================================

mp_hands = mp.solutions.hands
mp_drawing = mp.solutions.drawing_utils
lamp = Lamp()
trajectory = []

# ============================================================
# 2. START HAND DETECTION
# ============================================================

def start_hand_tracking(video_source=0):

    # Open webcam or video file
    camera = cv2.VideoCapture(video_source)

    if not camera.isOpened():
        print("Could not open video source")
        return

    # Initialize hand detector
    with mp_hands.Hands(
        static_image_mode=False,
        max_num_hands=1,
        min_detection_confidence=0.7,
        min_tracking_confidence=0.7
    ) as hands:

        while camera.isOpened():

            success, frame = camera.read()

            if not success:
                print("End of video or unable to read frame")
                break

            # Mirror the image
            frame = cv2.flip(frame, 1)

            # Convert BGR to RGB
            rgb_frame = cv2.cvtColor(
                frame,
                cv2.COLOR_BGR2RGB
            )

            # Detect hand landmarks
            results = hands.process(rgb_frame)

            # =================================================
            # 3. PROCESS DETECTED HAND
            # =================================================

            if results.multi_hand_landmarks:

                for hand_landmarks in results.multi_hand_landmarks:

                    # Draw all 21 landmarks
                    mp_drawing.draw_landmarks(
                        frame,
                        hand_landmarks,
                        mp_hands.HAND_CONNECTIONS
                    )

                    height, width, _ = frame.shape

                    # Extract index finger landmarks
                    index_base = hand_landmarks.landmark[5]
                    index_tip = hand_landmarks.landmark[8]

                    # =================================================
                    # 4. CALCULATE FINGER ORIENTATION
                    # =================================================

                    finger_angle = calculate_finger_orientation(
                        hand_landmarks
                    )

                    # Convert finger orientation into lamp joint angles
                    joint_angles = lamp.move_to_orientation(finger_angle)

                    # Save joint configuration for simulation
                    trajectory.append(joint_angles)

                    # Convert normalized coordinates to pixels
                    x1 = int(index_base.x * width)
                    y1 = int(index_base.y * height)

                    x2 = int(index_tip.x * width)
                    y2 = int(index_tip.y * height)

                    # =================================================
                    # 5. CALCULATE POINTING DIRECTION
                    # =================================================

                    dx = x2 - x1
                    dy = y2 - y1

                    direction = np.array(
                        [dx, dy],
                        dtype=float
                    )

                    magnitude = np.linalg.norm(direction)

                    if magnitude > 0:
                        direction = direction / magnitude

                    # =================================================
                    # 6. DRAW POINTING ARROW
                    # =================================================

                    cv2.arrowedLine(
                        frame,
                        (x1, y1),
                        (x2, y2),
                        (0, 255, 0),
                        4,
                        tipLength=0.25
                    )

                    # =================================================
                    # 7. DISPLAY DIRECTION VECTOR
                    # =================================================

                    cv2.putText(
                        frame,
                        f"Direction: ({direction[0]:.2f}, {direction[1]:.2f})",
                        (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (0, 255, 0),
                        2
                    )

                    # =================================================
                    # 8. DISPLAY FINGER ANGLE
                    # =================================================

                    cv2.putText(
                        frame,
                        f"Finger angle: {finger_angle:.1f} degrees",
                        (20, 80),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (255, 0, 0),
                        2
                    )

            # =================================================
            # 9. DISPLAY VIDEO
            # =================================================

            cv2.imshow(
                "Robotic Lamp - Hand Tracking",
                frame
            )

            # Press Q to exit
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    # ============================================================
    # 10. RELEASE RESOURCES
    # ============================================================

    camera.release()
    cv2.destroyAllWindows()
    return trajectory


# ============================================================
# 11. RUN PROGRAM
# ============================================================

if __name__ == "__main__":
    start_hand_tracking(0)
