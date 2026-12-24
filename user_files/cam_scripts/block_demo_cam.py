"""A camera script that needs no camera: a drawn picture with a ball going round, and a primary target that swings slowly
from side to side in front of the arm. Used by the "Block demo" program."""
import math
import time

import cv2
import numpy as np

target_space = "world"
primary_target = [0.9, 0.0, 0.15]
targets = []


def get_frame():
    global primary_target
    t = time.time()
    primary_target = [0.9, 0.2 * math.sin(t * 0.5), 0.15]
    frame = np.full((240, 320, 3), 40, np.uint8)
    cv2.circle(frame, (int(160 + 90 * math.cos(t)), int(120 + 70 * math.sin(t))), 18, (60, 160, 240), -1)
    cv2.putText(frame, "Block demo", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 1, cv2.LINE_AA)
    return frame
