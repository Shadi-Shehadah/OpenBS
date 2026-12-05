
import cv2

from vision.hand_tracker import start_hand_tracking

# video_path = "videos/vid_down.mp4"

# start_hand_tracking(video_path)
##################

from vision.hand_tracker import start_hand_tracking
from simulation.lamp_sim import launch_simulation


# Read recorded video and calculate lamp joint angles
trajectory = start_hand_tracking("videos/video_up.mp4")


# Animate the robotic lamp after processing the video
if trajectory:

    print("Hand tracking completed!")
    print("Number of recorded poses:", len(trajectory))

    launch_simulation(
        *trajectory[0],
        trajectory=trajectory
    )
