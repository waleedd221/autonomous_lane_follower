"""
Fisheye undistortion for the lane camera (no ROS here, so it can be tested alone).

Loads the file written by calibrate_fisheye.py (K, D, image size) and turns each
fisheye frame into a straight-line (pinhole) image. The pinhole camera matrix of
that straightened image is `self.K_new`, which the bird's-eye view then uses.
"""
import math
import cv2
import numpy as np


class FisheyeUndistorter:

    def __init__(self, path, zoom=0.8):
        fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
        if not fs.isOpened():
            raise FileNotFoundError(path)
        self.K = fs.getNode('K').mat()
        self.D = fs.getNode('D').mat().reshape(4, 1)
        self.size = (int(fs.getNode('image_width').real()), int(fs.getNode('image_height').real()))
        fs.release()

        # Straightened image: same centre, focal length scaled by `zoom`
        # (zoom < 1 keeps more of the wide fisheye view, zoom = 1 crops more).
        self.K_new = self.K.copy()
        self.K_new[0, 0] *= zoom
        self.K_new[1, 1] *= zoom
        self.map1, self.map2 = cv2.fisheye.initUndistortRectifyMap(
            self.K, self.D, np.eye(3), self.K_new, self.size, cv2.CV_16SC2)

    @property
    def hfov(self):
        """Horizontal field of view of the straightened image (rad)."""
        return 2.0 * math.atan(self.size[0] / 2.0 / self.K_new[0, 0])

    def __call__(self, bgr):
        if (bgr.shape[1], bgr.shape[0]) != self.size:
            raise ValueError(f'frame is {bgr.shape[1]}x{bgr.shape[0]}, calibration is '
                             f'{self.size[0]}x{self.size[1]} - use the same resolution')
        # White outside the valid area, so it is never mistaken for black tape.
        return cv2.remap(bgr, self.map1, self.map2, interpolation=cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=(255, 255, 255))
