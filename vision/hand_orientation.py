
import numpy as np


def calculate_finger_orientation(hand_landmarks):

    # Get index finger base and tip
    base = hand_landmarks.landmark[5]
    tip = hand_landmarks.landmark[8]

    # Calculate image displacement
    dx = tip.x - base.x
    dy = tip.y - base.y

    # Calculate orientation
    angle = np.degrees(np.arctan2(-dy, dx))

    return angle
