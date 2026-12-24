"""DR-SPAAM person detector as a ROS 2 node: LaserScan in, vision_msgs/Detection3DArray out (lidar frame)."""

from __future__ import annotations

import io
import math
import pathlib

import numpy as np

# DR-SPAAM (2020) still uses np.int, np.float and np.bool, which numpy 1.24 removed.
for _alias, _builtin in (("int", int), ("float", float), ("bool", bool)):
    if _alias not in np.__dict__:
        setattr(np, _alias, _builtin)

import rclpy  # noqa: E402  must come after the numpy aliases above, like every import below
import torch  # noqa: E402
from arena_rclpy_mixins.params import Param, ParamGroup  # noqa: E402
from arena_rclpy_mixins.spin import spin_node  # noqa: E402
from dr_spaam.detector import Detector  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose  # noqa: E402

DEFAULT_CHECKPOINT = str(pathlib.Path(__file__).resolve().parent / "model" / "ckpt_jrdb_ann_dr_spaam_e20.pth")
NO_RETURN = 29.99  # the range DR-SPAAM was trained with for beams that hit nothing
OUTPUT_TOPIC = "people_detections"  # every Arena detector publishes here, so the perception node reads any of them


class DetectorParams(ParamGroup):
    CHECKPOINT = Param[str]("checkpoint", DEFAULT_CHECKPOINT, "DR-SPAAM weights file (.pth).")
    INPUT_TOPIC = Param[str]("input_topic", "lidar", "LaserScan to detect people in.")
    CONF_THRESHOLD = Param[float]("conf_threshold", 0.5, "Detections below this confidence are dropped.")
    NUM_BEAMS = Param[int]("num_beams", 1091, "Beams the scan is resampled to; 1091 matches the JRDB training data.")


def resample(ranges: np.ndarray, num_beams: int) -> np.ndarray:
    """Pick num_beams evenly spaced beams (nearest beam, no interpolation)."""
    index = np.round(np.linspace(0, len(ranges) - 1, num_beams)).astype(int)
    return ranges[index]


def clean_ranges(ranges: np.ndarray) -> np.ndarray:
    """Replace missing returns (inf, nan, 0) with the no-return range DR-SPAAM expects."""
    ranges = np.asarray(ranges, dtype=np.float32).copy()
    ranges[~np.isfinite(ranges) | (ranges <= 0.0)] = NO_RETURN
    return np.minimum(ranges, NO_RETURN)


def to_lidar_frame(xy: np.ndarray, angle_min: float, angle_increment: float, num_points: int) -> np.ndarray:
    """Rotate DR-SPAAM points (angles centred on 0) onto the scan's real angles."""
    center = angle_min + angle_increment * (num_points - 1) / 2.0
    c, s = math.cos(center), math.sin(center)
    x, y = xy[:, 0], xy[:, 1]
    return np.stack([c * x - s * y, s * x + c * y], axis=1)


def is_panoramic(fov_deg: float, beams: int) -> bool:
    """Whether the last beam of the scan is next to the first one."""
    return fov_deg * beams / (beams - 1) > 359.0


class DrSpaamNode(Node):
    def __init__(self) -> None:
        super().__init__("dr_spaam")
        params = DetectorParams(self)
        checkpoint = pathlib.Path(params.CHECKPOINT.value)
        if not checkpoint.is_file():
            raise FileNotFoundError(f"DR-SPAAM weights not found at {checkpoint}, see README.md")
        self.checkpoint = str(checkpoint)
        self.conf_threshold = params.CONF_THRESHOLD.value
        self.num_beams = params.NUM_BEAMS.value
        self.use_gpu = torch.cuda.is_available()
        self.panoramic = True
        self.detector = self.load_model()
        self.fov_deg: float | None = None
        self.publisher = self.create_publisher(Detection3DArray, OUTPUT_TOPIC, 10)
        self.create_subscription(LaserScan, params.INPUT_TOPIC.value, self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f"DR-SPAAM ready on {'GPU' if self.use_gpu else 'CPU'}")

    def load_model(self) -> Detector:
        weights = io.BytesIO()
        torch.save(torch.load(self.checkpoint, map_location="cpu"), weights)
        weights.seek(0)
        return Detector(weights, model="DR-SPAAM", gpu=self.use_gpu, stride=1, panoramic_scan=self.panoramic)

    def on_scan(self, scan: LaserScan) -> None:
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        angle_min, increment = scan.angle_min, scan.angle_increment
        if increment < 0.0:  # DR-SPAAM expects counter-clockwise beams
            ranges = ranges[::-1]
            angle_min, increment = angle_min + increment * (len(ranges) - 1), -increment
        fov_deg = math.degrees(increment * (len(ranges) - 1))
        if self.fov_deg != fov_deg:
            panoramic = is_panoramic(fov_deg, len(ranges))
            if self.fov_deg is not None or panoramic != self.panoramic:
                self.panoramic = panoramic
                self.detector = self.load_model()
            self.detector.set_laser_fov(fov_deg)
            self.fov_deg = fov_deg

        xy, conf, _ = self.detector(resample(clean_ranges(ranges), self.num_beams))
        conf = np.ravel(conf)
        keep = conf >= self.conf_threshold
        xy = to_lidar_frame(np.asarray(xy)[keep], angle_min, increment, len(ranges))

        out = Detection3DArray()
        out.header = scan.header  # same stamp and frame as the scan
        detections: list[Detection3D] = []
        for (x, y), score in zip(xy, conf[keep], strict=True):
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = "person"
            hypothesis.hypothesis.score = float(score)
            hypothesis.pose.pose.position.x = float(x)
            hypothesis.pose.pose.position.y = float(y)
            detection = Detection3D()
            detection.header = scan.header
            detection.results = [hypothesis]
            detection.bbox.center.position.x = float(x)
            detection.bbox.center.position.y = float(y)
            detections.append(detection)
        out.detections = detections
        self.publisher.publish(out)


def main() -> None:
    rclpy.init()
    node = DrSpaamNode()
    try:
        spin_node(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
