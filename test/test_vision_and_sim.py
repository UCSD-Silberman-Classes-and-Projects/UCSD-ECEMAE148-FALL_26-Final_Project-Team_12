"""Tape detection on synthetic images, and the scenario simulator end to end."""
import numpy as np
import pytest

from roundabout_row.core.vision import (
    band_row,
    centroid_from_mask,
    color_masks,
    component_bottom_row,
    image_to_bgr,
)
from roundabout_row.sim.scenario import Scenario

cv2 = pytest.importorskip("cv2")

ORANGE_LO, ORANGE_HI = (5, 120, 120), (22, 255, 255)


def floor_with_band(row0, row1, bgr=(0, 110, 255)):
    img = np.full((176, 320, 3), 90, np.uint8)              # grey floor
    img[:, 40:46] = 255                                      # white lane edge on the side
    img[row0:row1, :] = bgr
    return img


def test_band_row_finds_the_bottom_of_the_tape():
    assert band_row(floor_with_band(120, 130), ORANGE_LO, ORANGE_HI) == pytest.approx(130 / 176)


def test_band_row_ignores_a_floor_without_tape():
    assert band_row(floor_with_band(0, 0), ORANGE_LO, ORANGE_HI) is None


def test_component_bottom_row_detects_a_diagonal_exit_mark():
    img = np.full((200, 300, 3), 90, np.uint8)
    cv2.line(img, (190, 40), (250, 140), (255, 0, 0), thickness=10)
    blue_lo, blue_hi = (95, 120, 70), (125, 255, 255)

    assert band_row(img, blue_lo, blue_hi, min_fraction=0.25, roi_width=0.9) is None
    assert component_bottom_row(img, blue_lo, blue_hi, min_area_fraction=0.005,
                                roi_width=0.9) == pytest.approx(146 / 200)


def test_component_bottom_row_rejects_small_blue_noise():
    img = np.full((200, 300, 3), 90, np.uint8)
    cv2.circle(img, (220, 100), 3, (255, 0, 0), thickness=-1)
    assert component_bottom_row(img, (95, 120, 70), (125, 255, 255),
                                min_area_fraction=0.005, roi_width=0.9) is None


def test_image_decoding_without_cv_bridge():
    bgr = floor_with_band(10, 20)
    rgb = bgr[:, :, ::-1].copy()
    out = image_to_bgr(rgb.tobytes(), 176, 320, 320 * 3, "rgb8")
    assert np.array_equal(out, bgr)
    padded = np.zeros((176, 320 * 3 + 8), np.uint8)
    padded[:, : 320 * 3] = bgr.reshape(176, -1)
    assert np.array_equal(image_to_bgr(padded.tobytes(), 176, 320, 320 * 3 + 8, "bgr8"), bgr)


def test_two_color_masks_produce_independent_centroids():
    img = np.full((100, 100, 3), 90, np.uint8)
    img[55:95, 60:65] = (0, 255, 0)
    img[55:95, 35:40] = (255, 0, 255)
    entry_exit_mask, ring_mask = color_masks(
        img,
        (((40, 100, 70), (85, 255, 255)), ((140, 100, 70), (170, 255, 255))),
    )

    entry_exit = centroid_from_mask(entry_exit_mask, camera_centerline=0.5, crop_width=1.0,
                                    roi_top=0.5, roi_bottom=0.95, min_row_pixels=3, min_valid_rows=5)
    ring = centroid_from_mask(ring_mask, camera_centerline=0.5, crop_width=1.0,
                              roi_top=0.5, roi_bottom=0.95, min_row_pixels=3, min_valid_rows=5)

    assert entry_exit == pytest.approx(0.24)
    assert ring == pytest.approx(-0.26)
    assert centroid_from_mask(np.zeros((100, 100), np.uint8), camera_centerline=0.5,
                              crop_width=1.0, roi_top=0.5, roi_bottom=0.95,
                              min_row_pixels=3, min_valid_rows=5) is None


@pytest.mark.parametrize("exit_name", ["right", "top", "left"])
def test_random_human_no_collisions(exit_name):
    sc = Scenario(exit_name, "random", seed=1)
    sc.run(240)
    s = sc.summary()
    assert s["entries"] >= 10
    assert s["collisions"] == 0 and s["stuck_in_ring"] == 0


def test_fast_steady_human_makes_us_wait_but_never_brake():
    sc = Scenario("left", "steady", human_speed=1.6)
    sc.run(240)
    s = sc.summary()
    assert s["entries"] >= 8 and s["collisions"] == 0 and s["made_human_brake"] == 0
    assert s["avg_wait_s"] > 1.0


def test_a_too_tight_rule_is_caught():
    from dataclasses import replace
    sc = Scenario("left", "random", seed=0)
    sc.ctrl.cfg = replace(sc.ctrl.cfg, t_clear=0.2, margin=0.0)
    sc.run(900)
    s = sc.summary()
    assert s["collisions"] + s["made_human_brake"] > 0
