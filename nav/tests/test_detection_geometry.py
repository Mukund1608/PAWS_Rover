import numpy as np
import pytest

from paws_nav.detection_geometry import iou, letterbox_params, nms_output_to_boxes


def empty_output(n_classes=80):
    return [np.zeros((0, 5)) for _ in range(n_classes)]


def test_letterbox_params_for_a_16_by_9_frame_into_640_square():
    scale, pad_x, pad_y, new_w, new_h = letterbox_params(1280, 720, 640, 640)
    assert scale == pytest.approx(0.5)
    assert (new_w, new_h) == (640, 360)
    assert (pad_x, pad_y) == (0, 140)


def test_letterbox_params_for_a_portrait_frame():
    scale, pad_x, pad_y, new_w, new_h = letterbox_params(720, 1280, 640, 640)
    assert scale == pytest.approx(0.5)
    assert (new_w, new_h) == (360, 640)
    assert (pad_x, pad_y) == (140, 0)


def test_boxes_are_mapped_back_to_the_original_frame():
    # frame 1280x720 -> input 640x640: scale 0.5, 140 px of padding top and bottom
    out = empty_output()
    out[16] = np.array([[0.35, 0.25, 0.65, 0.5, 0.9]])      # a dog: y 224-416, x 160-320 in input pixels
    boxes = nms_output_to_boxes(out, 640, 640, 0.5, 0, 140, 1280, 720)
    assert len(boxes) == 1
    class_id, score, (x1, y1, x2, y2) = boxes[0]
    assert class_id == 16 and score == pytest.approx(0.9)
    assert (x1, y1, x2, y2) == pytest.approx((320.0, 168.0, 640.0, 552.0))


def test_a_box_covering_the_whole_letterboxed_image_maps_to_the_whole_frame():
    out = empty_output()
    out[0] = np.array([[140 / 640, 0.0, 500 / 640, 1.0, 0.8]])   # exactly the unpadded region
    (_, _, box), = nms_output_to_boxes(out, 640, 640, 0.5, 0, 140, 1280, 720)
    assert box == pytest.approx((0.0, 0.0, 1280.0, 720.0))


def test_low_scores_are_dropped_and_the_rest_sorted_best_first():
    out = empty_output()
    out[56] = np.array([[0.2, 0.2, 0.4, 0.4, 0.5], [0.5, 0.5, 0.7, 0.7, 0.9], [0.1, 0.1, 0.2, 0.2, 0.1]])
    boxes = nms_output_to_boxes(out, 640, 640, 0.5, 0, 140, 1280, 720, conf_floor=0.35)
    assert [round(b[1], 2) for b in boxes] == [0.9, 0.5]


def test_coordinates_are_clipped_to_the_frame():
    out = empty_output()
    out[0] = np.array([[0.0, -0.1, 1.0, 1.2, 0.9]])
    (_, _, (x1, y1, x2, y2)), = nms_output_to_boxes(out, 640, 640, 0.5, 0, 140, 1280, 720)
    assert 0 <= x1 and x2 <= 1280 and 0 <= y1 and y2 <= 720


def test_a_model_that_returns_input_pixels_is_tolerated():
    out = empty_output()
    out[16] = np.array([[224.0, 160.0, 416.0, 320.0, 0.9]])
    (_, _, box), = nms_output_to_boxes(out, 640, 640, 0.5, 0, 140, 1280, 720)
    assert box == pytest.approx((320.0, 168.0, 640.0, 552.0))


def test_empty_output_gives_no_boxes():
    assert nms_output_to_boxes(empty_output(), 640, 640, 0.5, 0, 140, 1280, 720) == []


def test_iou():
    assert iou((0, 0, 10, 10), (0, 0, 10, 10)) == pytest.approx(1.0)
    assert iou((0, 0, 10, 10), (20, 20, 30, 30)) == 0.0
    assert iou((0, 0, 10, 10), (5, 0, 15, 10)) == pytest.approx(1 / 3)
