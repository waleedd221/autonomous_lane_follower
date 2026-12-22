"""Lane detection on drawn bird's-eye pictures: accept tape, reject dark floor marks."""
import math
import os

from auto_robot_perception.lane_detector import LaneDetector
import cv2
import numpy as np
import pytest


def detector():
    return LaneDetector(dark_thresh=120, adaptive_c=15)


def floor(d, grey):
    noise = np.random.default_rng(0).normal(0, 4, (d.bev_h, d.bev_w))
    return np.clip(grey + noise, 0, 255).astype(np.uint8)


def draw_line(d, img, y0, heading, grey, width=0.019, x0=0.30, x1=1.00):
    """Draw a strip crossing X = 0 at Y = y0, seen by a robot turned left by heading."""
    m = -math.tan(heading)
    p = [d._ground_to_bev(x, y0 + m * x) for x in (x0, x1)]
    cv2.line(img, *[tuple(int(round(v)) for v in q) for q in p], grey,
             max(1, int(round(width / d.res))))


def detect(d, img):
    mask = d._threshold(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
    return d._lane_from_lines(d._find_lines(mask))


@pytest.mark.parametrize('floor_grey, tape_grey', [(200, 60), (200, 85), (134, 45), (134, 75)])
@pytest.mark.parametrize('heading_deg', [-20, -5, 0, 5, 20])
def test_finds_tape_on_bright_and_dim_floors(floor_grey, tape_grey, heading_deg):
    d = detector()
    img = floor(d, floor_grey)
    heading = math.radians(heading_deg)
    for y in (-0.2, 0.2):
        draw_line(d, img, y, heading, tape_grey)
    r = detect(d, img)
    assert r['detected']
    assert abs(r['offset']) < 0.02
    assert abs(r['heading_error'] - heading) < math.radians(1.5)


def test_bare_dim_floor_has_no_lane():
    d = detector()
    assert not detect(d, floor(d, 125))['detected']


def test_ignores_thin_tile_joints():
    d = detector()
    img = floor(d, 134)
    for y in (-0.2, 0.2):
        draw_line(d, img, y, 0.0, 95, width=0.005)
    assert not detect(d, img)['detected']


def test_ignores_wide_dark_areas():
    d = detector()
    img = floor(d, 134)
    draw_line(d, img, 0.2, 0.0, 70, width=0.12)
    assert not detect(d, img)['detected']


def test_ignores_short_marks_unless_already_following():
    d = detector()
    img = floor(d, 134)
    draw_line(d, img, 0.2, 0.0, 50, x0=0.40, x1=0.55)
    assert not detect(d, img)['detected']
    d._tracking = True          # e.g. the last piece of tape at the end of the track
    assert detect(d, img)['detected']


def test_finds_real_tape_on_the_tile_floor():
    """Bird's-eye picture from the robot (22 Dec): thin tape that fades with distance."""
    d = detector()
    img = cv2.imread(os.path.join(os.path.dirname(__file__), 'data', 'real_tape_on_tiles.png'))
    lines = d._find_lines(d._threshold(img))
    r = d._lane_from_lines(lines)
    assert len(lines) == 2
    assert r['detected']
    assert abs(r['offset']) < 0.02
    assert abs(r['heading_error']) < math.radians(2)


def test_tape_pair_wins_over_dark_patch_between():
    """Dark marks seen by the robot (22 Dec): two tapes and a longer patch between them."""
    d = detector()
    path = os.path.join(os.path.dirname(__file__), 'data', 'real_marks_with_patch.png')
    mask = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    d._strong = mask > 0
    r = d._lane_from_lines(d._find_lines(mask))
    assert r['detected']
    assert abs(r['offset']) < 0.02


def test_floor_beside_a_reflection_is_not_dark():
    d = detector()
    img = floor(d, 134)
    for y in (-0.05, 0.05):
        draw_line(d, img, y, 0.0, 240, width=0.03)
    assert not detect(d, img)['detected']
