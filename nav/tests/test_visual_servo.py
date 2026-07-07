import pytest

from paws_nav.visual_servo import Detection, compute_target_bearing, is_target_reached


def _detection(offset_x_px=0.0, bbox_width_px=50.0, bbox_height_px=50.0,
                image_width_px=640.0, image_height_px=480.0):
    return Detection(
        offset_x_px=offset_x_px,
        bbox_width_px=bbox_width_px,
        bbox_height_px=bbox_height_px,
        image_width_px=image_width_px,
        image_height_px=image_height_px,
    )


def test_centered_target_holds_current_heading():
    d = _detection(offset_x_px=0.0)
    bearing = compute_target_bearing(current_heading_deg=90.0, detection=d, camera_fov_deg=60.0)
    assert bearing == pytest.approx(90.0)


def test_target_right_of_center_gives_positive_correction():
    d = _detection(offset_x_px=160.0, image_width_px=640.0)
    bearing = compute_target_bearing(current_heading_deg=0.0, detection=d, camera_fov_deg=60.0)
    # Half-image offset at 60 deg FOV -> +15 deg correction.
    assert bearing == pytest.approx(15.0)


def test_target_left_of_center_gives_negative_correction():
    d = _detection(offset_x_px=-160.0, image_width_px=640.0)
    bearing = compute_target_bearing(current_heading_deg=0.0, detection=d, camera_fov_deg=60.0)
    assert bearing == pytest.approx(-15.0)


def test_full_frame_offset_spans_half_the_fov():
    d = _detection(offset_x_px=320.0, image_width_px=640.0)
    bearing = compute_target_bearing(current_heading_deg=0.0, detection=d, camera_fov_deg=90.0)
    assert bearing == pytest.approx(45.0)


def test_result_wraps_around_180():
    d = _detection(offset_x_px=320.0, image_width_px=640.0)
    bearing = compute_target_bearing(current_heading_deg=170.0, detection=d, camera_fov_deg=90.0)
    assert bearing == pytest.approx(-145.0)


def test_small_bbox_is_not_reached():
    d = _detection(bbox_width_px=20.0, bbox_height_px=20.0, image_width_px=640.0, image_height_px=480.0)
    assert is_target_reached(d, reached_area_ratio=0.25) is False


def test_large_bbox_is_reached():
    d = _detection(bbox_width_px=400.0, bbox_height_px=350.0, image_width_px=640.0, image_height_px=480.0)
    assert is_target_reached(d, reached_area_ratio=0.25) is True


def test_reached_is_a_closed_threshold():
    # bbox area exactly equal to reached_area_ratio * image area -> reached.
    d = _detection(bbox_width_px=320.0, bbox_height_px=240.0, image_width_px=640.0, image_height_px=480.0)
    ratio = (320.0 * 240.0) / (640.0 * 480.0)
    assert is_target_reached(d, reached_area_ratio=ratio) is True
