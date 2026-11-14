"""Visual servoing for final approach: CV bounding-box detections -> a target
bearing the existing heading controller can steer to.

Pure Python/NumPy, no ROS/CV dependency. Reuses `wrap_to_180` from
heading_controller so the two modules can't drift apart on angle-wrapping
convention, and its output (`target_bearing_deg`) is designed to feed
straight into `heading_controller.compute_motor_commands` as
`target_bearing_deg` -- no separate motor-mixing logic here.
"""

from dataclasses import dataclass

from paws_nav.heading_controller import wrap_to_180


@dataclass
class Detection:
    """One frame's CV detection, in image-pixel coordinates.

    `offset_x_px` is the target's horizontal pixel offset from image center;
    positive means the target is to the right of center, matching the
    heading controller's convention that positive error steers right.
    """

    offset_x_px: float
    bbox_width_px: float
    bbox_height_px: float
    image_width_px: float
    image_height_px: float


def compute_target_bearing(current_heading_deg, detection: Detection, camera_fov_deg):
    """Map a frame's horizontal pixel offset to a target bearing in degrees.

    Args:
        current_heading_deg: rover's current compass heading.
        detection: this frame's Detection.
        camera_fov_deg: camera's horizontal field of view. Required, no
            default -- it's a fixed property of the mounted camera/lens and
            must be measured/calibrated per rig, same reasoning as
            lawnmower's required `swath_width_m`.

    Returns:
        target_bearing_deg, wrapped to (-180, 180], suitable to pass
        directly as `target_bearing_deg` into
        `heading_controller.compute_motor_commands`.
    """
    half_width = detection.image_width_px / 2.0
    correction_deg = (detection.offset_x_px / half_width) * (camera_fov_deg / 2.0)
    return wrap_to_180(current_heading_deg + correction_deg)


def is_target_reached(detection: Detection, reached_area_ratio):
    """True once the bounding box covers at least `reached_area_ratio` of the
    frame -- a vision-only proxy for "close enough" that fires
    MissionEvent.TARGET_REACHED, no separate range sensor required.

    `reached_area_ratio` is required, no default -- it depends on the
    physical target size and camera geometry and needs calibrating per rig.
    """
    bbox_area = detection.bbox_width_px * detection.bbox_height_px
    image_area = detection.image_width_px * detection.image_height_px
    return (bbox_area / image_area) >= reached_area_ratio
