import cv2
import numpy as np

from panda_vision.evaluate_sorting import BINS, in_bin
from panda_vision.adaptive_hsv import segment_colors


def scene():
    img = np.full((320, 640, 3), 120, np.uint8)
    # (colour id, BGR, top-left corner) of three 30 px cubes
    cubes = [("R", (0, 0, 220), (50, 40)),
             ("G", (0, 200, 0), (300, 200)),
             ("B", (220, 0, 0), (560, 270))]
    for _, bgr, (x, y) in cubes:
        cv2.rectangle(img, (x, y), (x + 29, y + 29), bgr, -1)
    return img, cubes


def test_each_cube_is_found_at_its_centre():
    img, cubes = scene()
    found = segment_colors(img)
    for cid, _, (x, y) in cubes:
        assert len(found[cid]) == 1
        cx, cy, _ = found[cid][0]
        assert abs(cx - (x + 14.5)) < 1.0 and abs(cy - (y + 14.5)) < 1.0


def test_shaded_side_face_does_not_pull_the_centroid():
    img, _ = scene()
    # a darker side face glued to the right of the red cube
    cv2.rectangle(img, (80, 40), (89, 69), (0, 0, 110), -1)
    cx, _, _ = segment_colors(img)["R"][0]
    assert abs(cx - 64.5) < 1.5  # top face only; the whole blob would give 69.5


def test_empty_scene_gives_no_blobs():
    found = segment_colors(np.full((320, 640, 3), 120, np.uint8))
    assert all(blobs == [] for blobs in found.values())


def test_sorting_requires_a_puck_at_resting_height_in_its_own_bin():
    for colour, (x, y) in BINS.items():
        assert in_bin(colour, (x, y, 0.392))
        assert not in_bin(colour, (x, y, 0.55))
        assert not in_bin(colour, (x, y, 0.380))
        assert not in_bin(colour, (x + 0.10, y, 0.392))
