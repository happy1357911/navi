#!/usr/bin/env python3
"""
Auto bear pick/place controller for the Wildbot car.

This file is intentionally standalone. It does not modify any existing
hardware/controller/docker configuration. Run it from a ROS 2 environment
where kros_car and the camera/YOLO node are already running.
"""

import json
import math
import time
from dataclasses import dataclass
from enum import Enum
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


# ============================================================
# Arm angles copied from arm_gripper_sequence.py
# Unit here is degree. ROS JointTrajectory positions use radians.
# ============================================================

ARM_JOINT_NAMES = [
    "arm_1_joint",
    "arm_2_joint",
    "gripper_joint",
]

ARM1_MIN_DEG = 30.0
ARM1_MAX_DEG = 210.0
ARM2_MIN_DEG = 0.0
ARM2_MAX_DEG = 240.0

DEFAULT_ARM1_DOWN_DEG = 143.0
DEFAULT_ARM2_DOWN_DEG = 126.0
DEFAULT_ARM1_LIFT_DEG = 143.0
DEFAULT_ARM2_LIFT_DEG = 69.0
DEFAULT_GRIPPER_OPEN_DEG = 189.0
DEFAULT_GRIPPER_CLOSE_SOFT_DEG = 144.5
DEFAULT_GRIPPER_CLOSE_HARD_DEG = 138.0


def deg_to_rad(deg: float) -> float:
    return deg * math.pi / 180.0


def rad_to_deg(rad: float) -> float:
    return rad * 180.0 / math.pi


def sec_to_duration(sec_float: float) -> Duration:
    sec = int(sec_float)
    nanosec = int((sec_float - sec) * 1e9)
    return Duration(sec=sec, nanosec=nanosec)


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def split_csv(value: str) -> List[str]:
    return [item.strip().lower() for item in value.split(",") if item.strip()]


def as_float(value: Any, default: Optional[float] = None) -> Optional[float]:
    if value is None:
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def get_first(data: Dict[str, Any], keys: Sequence[str], default: Any = None) -> Any:
    for key in keys:
        if key in data:
            return data[key]
    return default


@dataclass
class Detection:
    label: str
    confidence: float
    center_x: float
    center_y: float
    bbox_width: float
    bbox_height: float
    image_width: float
    image_height: float
    depth_m: Optional[float]
    stamp_sec: float

    def horizontal_error_px(self) -> float:
        return self.center_x - self.image_width / 2.0

    def bbox_height_ratio(self) -> float:
        if self.image_height <= 0:
            return 0.0
        return self.bbox_height / self.image_height


class AutoPickState(Enum):
    SEARCH_BEAR = "SEARCH_BEAR"
    APPROACH_BEAR = "APPROACH_BEAR"
    ADAPTIVE_GRIP_WAIT = "ADAPTIVE_GRIP_WAIT"
    PICK_WAIT = "PICK_WAIT"
    SEARCH_PLACE = "SEARCH_PLACE"
    APPROACH_PLACE = "APPROACH_PLACE"
    PLACE_WAIT = "PLACE_WAIT"
    DONE = "DONE"
    ERROR = "ERROR"


class BearAutoPickNode(Node):
    def __init__(self) -> None:
        super().__init__("bear_auto_pick_node")

        self.declare_parameters(
            namespace="",
            parameters=[
                ("detection_topic", "/yolo/detections"),
                ("cmd_vel_topic", "/base_controller/cmd_vel"),
                ("trajectory_topic", "/arm_controller/joint_trajectory"),
                ("joint_state_topic", "/joint_states"),
                ("dry_run", True),
                ("debug", False),
                ("self_check", False),
                ("self_check_require_live_topics", False),
                ("enable_search_motion", False),
                ("allow_reverse", False),
                ("require_arm_subscriber", True),
                ("default_bear_kind", "soft"),
                ("min_confidence", 0.45),
                ("detection_timeout_sec", 1.0),
                ("timer_period_sec", 0.1),
                ("image_width", 1280.0),
                ("image_height", 720.0),
                ("center_tolerance_px", 55.0),
                ("max_linear_speed", 0.08),
                ("max_angular_speed", 0.22),
                ("search_angular_speed", 0.10),
                ("angular_kp", 0.0012),
                ("linear_kp", 0.25),
                ("target_distance_bear_m", 0.43),
                ("target_distance_place_m", 0.50),
                ("distance_tolerance_m", 0.04),
                ("bear_bbox_height_ratio", 0.50),
                ("place_bbox_height_ratio", 0.45),
                ("soft_bear_labels", "soft_bear,soft,bear_soft"),
                ("hard_bear_labels", "hard_bear,hard,bear_hard"),
                ("generic_bear_labels", "bear,teddy_bear"),
                ("place_labels", "place_zone,placement_zone,drop_zone,box"),
                ("arm1_down_deg", DEFAULT_ARM1_DOWN_DEG),
                ("arm2_down_deg", DEFAULT_ARM2_DOWN_DEG),
                ("arm1_lift_deg", DEFAULT_ARM1_LIFT_DEG),
                ("arm2_lift_deg", DEFAULT_ARM2_LIFT_DEG),
                ("gripper_open_deg", DEFAULT_GRIPPER_OPEN_DEG),
                ("gripper_close_soft_deg", DEFAULT_GRIPPER_CLOSE_SOFT_DEG),
                ("gripper_close_hard_deg", DEFAULT_GRIPPER_CLOSE_HARD_DEG),
                # MODIFY HERE - GRIP MODE
                # fixed: use gripper_close_soft_deg / gripper_close_hard_deg.
                # adaptive_stall: close past the object, let kros_car gripper
                # anti-stall back off, then read /joint_states and hold there.
                ("grip_mode", "adaptive_stall"),
                ("adaptive_probe_close_deg", DEFAULT_GRIPPER_CLOSE_HARD_DEG),
                ("adaptive_probe_min_deg", DEFAULT_GRIPPER_CLOSE_HARD_DEG),
                ("adaptive_close_wait_sec", 0.8),
                ("adaptive_max_wait_sec", 4.0),
                ("adaptive_gripper_stable_epsilon_deg", 1.0),
                ("adaptive_gripper_stable_time_sec", 0.4),
                ("adaptive_fallback_hold_deg", DEFAULT_GRIPPER_CLOSE_HARD_DEG),
                ("arm_action_extra_wait_sec", 0.8),
            ],
        )

        self.detection_topic = self.get_parameter("detection_topic").value
        self.cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        self.trajectory_topic = self.get_parameter("trajectory_topic").value
        self.joint_state_topic = self.get_parameter("joint_state_topic").value

        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.debug = bool(self.get_parameter("debug").value)
        self.self_check = bool(self.get_parameter("self_check").value)
        self.self_check_require_live_topics = bool(
            self.get_parameter("self_check_require_live_topics").value
        )
        if self.self_check and not self.dry_run:
            self.get_logger().warn(
                "self_check=true forces dry_run=true. No motion commands will be sent."
            )
            self.dry_run = True

        self.enable_search_motion = bool(
            self.get_parameter("enable_search_motion").value
        )
        self.allow_reverse = bool(self.get_parameter("allow_reverse").value)
        self.require_arm_subscriber = bool(
            self.get_parameter("require_arm_subscriber").value
        )
        self.default_bear_kind = str(self.get_parameter("default_bear_kind").value)

        self.min_confidence = float(self.get_parameter("min_confidence").value)
        self.detection_timeout_sec = float(
            self.get_parameter("detection_timeout_sec").value
        )
        self.image_width = float(self.get_parameter("image_width").value)
        self.image_height = float(self.get_parameter("image_height").value)
        self.center_tolerance_px = float(
            self.get_parameter("center_tolerance_px").value
        )

        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        self.max_angular_speed = float(self.get_parameter("max_angular_speed").value)
        self.search_angular_speed = float(
            self.get_parameter("search_angular_speed").value
        )
        self.angular_kp = float(self.get_parameter("angular_kp").value)
        self.linear_kp = float(self.get_parameter("linear_kp").value)

        self.target_distance_bear_m = float(
            self.get_parameter("target_distance_bear_m").value
        )
        self.target_distance_place_m = float(
            self.get_parameter("target_distance_place_m").value
        )
        self.distance_tolerance_m = float(
            self.get_parameter("distance_tolerance_m").value
        )
        self.bear_bbox_height_ratio = float(
            self.get_parameter("bear_bbox_height_ratio").value
        )
        self.place_bbox_height_ratio = float(
            self.get_parameter("place_bbox_height_ratio").value
        )

        self.soft_bear_labels = set(
            split_csv(str(self.get_parameter("soft_bear_labels").value))
        )
        self.hard_bear_labels = set(
            split_csv(str(self.get_parameter("hard_bear_labels").value))
        )
        self.generic_bear_labels = set(
            split_csv(str(self.get_parameter("generic_bear_labels").value))
        )
        self.place_labels = set(split_csv(str(self.get_parameter("place_labels").value)))

        self.arm1_down_deg = float(self.get_parameter("arm1_down_deg").value)
        self.arm2_down_deg = float(self.get_parameter("arm2_down_deg").value)
        self.arm1_lift_deg = float(self.get_parameter("arm1_lift_deg").value)
        self.arm2_lift_deg = float(self.get_parameter("arm2_lift_deg").value)
        self.gripper_open_deg = float(self.get_parameter("gripper_open_deg").value)
        self.gripper_close_soft_deg = float(
            self.get_parameter("gripper_close_soft_deg").value
        )
        self.gripper_close_hard_deg = float(
            self.get_parameter("gripper_close_hard_deg").value
        )
        self.grip_mode = str(self.get_parameter("grip_mode").value).strip().lower()
        if self.grip_mode not in {"fixed", "adaptive_stall"}:
            self.get_logger().warn(
                f"Unknown grip_mode={self.grip_mode!r}; using adaptive_stall."
            )
            self.grip_mode = "adaptive_stall"
        self.adaptive_probe_close_deg = float(
            self.get_parameter("adaptive_probe_close_deg").value
        )
        self.adaptive_probe_min_deg = float(
            self.get_parameter("adaptive_probe_min_deg").value
        )
        if self.adaptive_probe_close_deg < self.adaptive_probe_min_deg:
            self.get_logger().warn(
                "adaptive_probe_close_deg is below the configured safety floor. "
                f"Clamping {self.adaptive_probe_close_deg:.1f}deg -> "
                f"{self.adaptive_probe_min_deg:.1f}deg."
            )
            self.adaptive_probe_close_deg = self.adaptive_probe_min_deg
        self.adaptive_close_wait_sec = float(
            self.get_parameter("adaptive_close_wait_sec").value
        )
        self.adaptive_max_wait_sec = float(
            self.get_parameter("adaptive_max_wait_sec").value
        )
        self.adaptive_gripper_stable_epsilon_deg = float(
            self.get_parameter("adaptive_gripper_stable_epsilon_deg").value
        )
        self.adaptive_gripper_stable_time_sec = float(
            self.get_parameter("adaptive_gripper_stable_time_sec").value
        )
        self.adaptive_fallback_hold_deg = float(
            self.get_parameter("adaptive_fallback_hold_deg").value
        )
        self.arm_action_extra_wait_sec = float(
            self.get_parameter("arm_action_extra_wait_sec").value
        )

        self.validate_arm_limits()
        self.validate_adaptive_grip_settings()

        self.cmd_vel_pub = self.create_publisher(TwistStamped, self.cmd_vel_topic, 10)
        self.arm_pub = self.create_publisher(JointTrajectory, self.trajectory_topic, 10)
        self.detection_sub = self.create_subscription(
            String,
            self.detection_topic,
            self.yolo_detection_callback,
            10,
        )
        self.joint_state_sub = self.create_subscription(
            JointState,
            self.joint_state_topic,
            self.joint_state_callback,
            10,
        )

        self.state = AutoPickState.SEARCH_BEAR
        self.latest_detections: List[Detection] = []
        self.latest_joint_map: Dict[str, float] = {}
        self.held_bear_kind = self.default_bear_kind
        self.held_gripper_deg: Optional[float] = None
        self.action_done_time_sec = 0.0
        self.adaptive_grip_start_sec = 0.0
        self.adaptive_stable_since_sec = 0.0
        self.last_adaptive_gripper_deg: Optional[float] = None
        self.last_log_time: Dict[str, float] = {}

        timer_period_sec = float(self.get_parameter("timer_period_sec").value)
        self.timer = self.create_timer(timer_period_sec, self.control_loop)

        self.get_logger().info("Bear auto-pick node started.")
        self.get_logger().info(f"YOLO detection topic: {self.detection_topic}")
        self.get_logger().info(f"Base command topic: {self.cmd_vel_topic}")
        self.get_logger().info(f"Arm trajectory topic: {self.trajectory_topic}")
        self.get_logger().info(
            f"Grip mode: {self.grip_mode}, "
            f"adaptive_probe_close_deg={self.adaptive_probe_close_deg:.1f}"
        )
        self.get_logger().info(f"Debug mode: {self.debug}")
        if self.dry_run:
            self.get_logger().warn(
                "dry_run=true. The node will not publish base or arm commands."
            )
        if self.debug:
            self.print_debug_configuration()

    # ============================================================
    # YOLO DETECTION INTERFACE - CONNECT THE CAR'S YOLO NODE HERE
    # ============================================================
    # Expected topic:
    #   std_msgs/msg/String on /yolo/detections by default.
    #
    # Accepted JSON examples:
    #
    # 1) Single detection:
    # {
    #   "label": "soft_bear",
    #   "confidence": 0.91,
    #   "center_x": 640,
    #   "center_y": 360,
    #   "bbox_width": 240,
    #   "bbox_height": 300,
    #   "image_width": 1280,
    #   "image_height": 720,
    #   "depth_m": 0.48
    # }
    #
    # 2) Multiple detections:
    # {
    #   "image_width": 1280,
    #   "image_height": 720,
    #   "detections": [
    #     {"label": "hard_bear", "confidence": 0.88, "bbox": [520, 220, 260, 310]},
    #     {"label": "place_zone", "confidence": 0.95, "bbox": [350, 180, 420, 280]}
    #   ]
    # }
    #
    # Labels recognized by default:
    #   soft bear: soft_bear, soft, bear_soft
    #   hard bear: hard_bear, hard, bear_hard
    #   generic bear: bear, teddy_bear
    #   place zone: place_zone, placement_zone, drop_zone, box
    #
    # If depth_m is present, distance control uses depth. If depth_m is
    # missing, the node falls back to bbox_height / image_height.
    # ============================================================

    def yolo_detection_callback(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            self.latest_detections = self.parse_yolo_payload(payload)
            if self.debug:
                self.debug_log(
                    "YOLO parsed detections: "
                    + self.format_detection_list(self.latest_detections)
                )
        except json.JSONDecodeError as exc:
            self.log_every(
                "bad_json",
                "warn",
                f"Invalid YOLO JSON on {self.detection_topic}: {exc}",
                2.0,
            )
        except Exception as exc:
            self.log_every(
                "bad_detection",
                "warn",
                f"Cannot parse YOLO detection payload: {exc}",
                2.0,
            )

    def parse_yolo_payload(self, payload: Any) -> List[Detection]:
        now_sec = self.now_sec()
        default_image_width = self.image_width
        default_image_height = self.image_height

        if isinstance(payload, dict):
            default_image_width = as_float(
                get_first(payload, ["image_width", "width", "img_width"]),
                default_image_width,
            )
            default_image_height = as_float(
                get_first(payload, ["image_height", "height", "img_height"]),
                default_image_height,
            )
            raw_items = get_first(payload, ["detections", "objects", "results"])
            if raw_items is None:
                raw_items = [payload]
        elif isinstance(payload, list):
            raw_items = payload
        else:
            raise ValueError("YOLO payload must be a JSON object or list.")

        detections = []
        for item in raw_items:
            if not isinstance(item, dict):
                self.debug_log(f"Ignoring non-object detection item: {item!r}")
                continue
            detection = self.parse_detection_item(
                item,
                default_image_width,
                default_image_height,
                now_sec,
            )
            if detection is None:
                self.debug_log(f"Ignoring detection with missing fields: {item!r}")
                continue
            if detection.confidence < self.min_confidence:
                self.debug_log(
                    f"Ignoring low-confidence detection: "
                    f"{detection.label}={detection.confidence:.2f}"
                )
                continue
            detections.append(detection)

        return detections

    def parse_detection_item(
        self,
        item: Dict[str, Any],
        default_image_width: float,
        default_image_height: float,
        now_sec: float,
    ) -> Optional[Detection]:
        label_raw = get_first(
            item,
            ["label", "class", "class_name", "name", "type", "target_type"],
        )
        if label_raw is None:
            return None

        label = str(label_raw).strip().lower()
        confidence = as_float(get_first(item, ["confidence", "score", "conf"]), 1.0)
        image_width = as_float(
            get_first(item, ["image_width", "width_image", "img_width"]),
            default_image_width,
        )
        image_height = as_float(
            get_first(item, ["image_height", "height_image", "img_height"]),
            default_image_height,
        )

        bbox_width = as_float(get_first(item, ["bbox_width", "box_width", "w"]))
        bbox_height = as_float(get_first(item, ["bbox_height", "box_height", "h"]))
        center_x = as_float(get_first(item, ["center_x", "cx", "x_center"]))
        center_y = as_float(get_first(item, ["center_y", "cy", "y_center"]))

        x1 = as_float(get_first(item, ["x1", "xmin", "left"]))
        y1 = as_float(get_first(item, ["y1", "ymin", "top"]))
        x2 = as_float(get_first(item, ["x2", "xmax", "right"]))
        y2 = as_float(get_first(item, ["y2", "ymax", "bottom"]))

        if None not in (x1, y1, x2, y2):
            bbox_width = max(0.0, float(x2) - float(x1))
            bbox_height = max(0.0, float(y2) - float(y1))
            center_x = float(x1) + bbox_width / 2.0
            center_y = float(y1) + bbox_height / 2.0

        bbox = item.get("bbox")
        if (
            isinstance(bbox, list)
            and len(bbox) >= 4
            and None in (center_x, center_y, bbox_width, bbox_height)
        ):
            b0 = as_float(bbox[0])
            b1 = as_float(bbox[1])
            b2 = as_float(bbox[2])
            b3 = as_float(bbox[3])
            if None not in (b0, b1, b2, b3):
                bbox_format = str(item.get("bbox_format", "xywh")).lower()
                if bbox_format == "xyxy":
                    bbox_width = max(0.0, float(b2) - float(b0))
                    bbox_height = max(0.0, float(b3) - float(b1))
                    center_x = float(b0) + bbox_width / 2.0
                    center_y = float(b1) + bbox_height / 2.0
                else:
                    bbox_width = float(b2)
                    bbox_height = float(b3)
                    center_x = float(b0) + bbox_width / 2.0
                    center_y = float(b1) + bbox_height / 2.0

        if None in (center_x, center_y, bbox_width, bbox_height):
            return None

        depth_m = as_float(
            get_first(item, ["depth_m", "distance_m", "z", "depth"]),
            None,
        )

        return Detection(
            label=label,
            confidence=float(confidence),
            center_x=float(center_x),
            center_y=float(center_y),
            bbox_width=float(bbox_width),
            bbox_height=float(bbox_height),
            image_width=float(image_width),
            image_height=float(image_height),
            depth_m=depth_m,
            stamp_sec=now_sec,
        )

    # ============================================================
    # State machine
    # ============================================================

    def control_loop(self) -> None:
        if self.state == AutoPickState.SEARCH_BEAR:
            self.handle_search_bear()
        elif self.state == AutoPickState.APPROACH_BEAR:
            self.handle_approach_bear()
        elif self.state == AutoPickState.ADAPTIVE_GRIP_WAIT:
            self.handle_adaptive_grip_wait()
        elif self.state == AutoPickState.PICK_WAIT:
            self.handle_action_wait(AutoPickState.SEARCH_PLACE, "Pick sequence done.")
        elif self.state == AutoPickState.SEARCH_PLACE:
            self.handle_search_place()
        elif self.state == AutoPickState.APPROACH_PLACE:
            self.handle_approach_place()
        elif self.state == AutoPickState.PLACE_WAIT:
            self.handle_action_wait(AutoPickState.DONE, "Place sequence done.")
        elif self.state == AutoPickState.DONE:
            self.stop_base("done")
            self.log_every("done", "info", "Auto pick/place is done.", 5.0)
        elif self.state == AutoPickState.ERROR:
            self.stop_base("error")

    def handle_search_bear(self) -> None:
        target, kind = self.find_best_bear()
        if target is None:
            self.search_or_stop("Waiting for bear detection.")
            return

        self.held_bear_kind = kind
        self.transition(AutoPickState.APPROACH_BEAR)
        self.get_logger().info(
            f"Bear detected: label={target.label}, kind={kind}, "
            f"confidence={target.confidence:.2f}"
        )

    def handle_approach_bear(self) -> None:
        target, kind = self.find_best_bear()
        if target is None:
            self.transition(AutoPickState.SEARCH_BEAR)
            return

        self.held_bear_kind = kind
        arrived = self.visual_servo_to_target(
            target,
            target_distance_m=self.target_distance_bear_m,
            bbox_ratio_threshold=self.bear_bbox_height_ratio,
            label_for_log="bear",
        )
        if not arrived:
            return

        self.stop_base("bear target reached")
        if self.publish_pick_sequence(kind):
            if self.adaptive_grip_enabled():
                self.transition(AutoPickState.ADAPTIVE_GRIP_WAIT)
            else:
                self.transition(AutoPickState.PICK_WAIT)

    def handle_search_place(self) -> None:
        target = self.find_best_place()
        if target is None:
            self.search_or_stop("Waiting for place-zone detection.")
            return

        self.transition(AutoPickState.APPROACH_PLACE)
        self.get_logger().info(
            f"Place zone detected: label={target.label}, "
            f"confidence={target.confidence:.2f}"
        )

    def handle_approach_place(self) -> None:
        target = self.find_best_place()
        if target is None:
            self.transition(AutoPickState.SEARCH_PLACE)
            return

        arrived = self.visual_servo_to_target(
            target,
            target_distance_m=self.target_distance_place_m,
            bbox_ratio_threshold=self.place_bbox_height_ratio,
            label_for_log="place",
        )
        if not arrived:
            return

        self.stop_base("place target reached")
        if self.publish_place_sequence(self.held_bear_kind):
            self.transition(AutoPickState.PLACE_WAIT)

    def handle_action_wait(self, next_state: AutoPickState, done_message: str) -> None:
        self.stop_base("arm action running")
        if self.now_sec() < self.action_done_time_sec:
            return
        self.get_logger().info(done_message)
        self.transition(next_state)

    def transition(self, new_state: AutoPickState) -> None:
        if new_state == self.state:
            return
        self.get_logger().info(f"State: {self.state.value} -> {new_state.value}")
        self.state = new_state

    # ============================================================
    # Visual servoing
    # ============================================================

    def visual_servo_to_target(
        self,
        target: Detection,
        target_distance_m: float,
        bbox_ratio_threshold: float,
        label_for_log: str,
    ) -> bool:
        error_x = target.horizontal_error_px()
        angular_z = clamp(
            -self.angular_kp * error_x,
            -self.max_angular_speed,
            self.max_angular_speed,
        )
        self.debug_log(
            f"visual_servo target={target.label} confidence={target.confidence:.2f} "
            f"error_x={error_x:.1f}px depth={target.depth_m} "
            f"bbox_ratio={target.bbox_height_ratio():.3f} "
            f"target_distance={target_distance_m:.2f}m"
        )

        if abs(error_x) > self.center_tolerance_px:
            self.publish_base_cmd(0.0, angular_z, f"centering {label_for_log}")
            self.log_every(
                f"center_{label_for_log}",
                "info",
                f"Centering {label_for_log}: error_x={error_x:.1f}px",
                1.0,
            )
            return False

        linear_x = self.compute_linear_speed(
            target,
            target_distance_m=target_distance_m,
            bbox_ratio_threshold=bbox_ratio_threshold,
        )
        if linear_x is None:
            self.publish_base_cmd(0.0, 0.0, f"{label_for_log} reached")
            self.log_every(
                f"arrived_{label_for_log}",
                "info",
                f"{label_for_log} target reached.",
                1.0,
            )
            return True

        self.publish_base_cmd(linear_x, angular_z, f"approaching {label_for_log}")
        self.log_every(
            f"approach_{label_for_log}",
            "info",
            self.distance_log_message(label_for_log, target, linear_x),
            1.0,
        )
        return False

    def compute_linear_speed(
        self,
        target: Detection,
        target_distance_m: float,
        bbox_ratio_threshold: float,
    ) -> Optional[float]:
        if target.depth_m is not None:
            error_m = target.depth_m - target_distance_m
            if error_m > self.distance_tolerance_m:
                return clamp(
                    self.linear_kp * error_m,
                    0.02,
                    self.max_linear_speed,
                )
            if error_m < -self.distance_tolerance_m and self.allow_reverse:
                return clamp(
                    self.linear_kp * error_m,
                    -self.max_linear_speed,
                    -0.02,
                )
            return None

        if target.bbox_height_ratio() < bbox_ratio_threshold:
            return self.max_linear_speed * 0.7

        return None

    def distance_log_message(
        self,
        label_for_log: str,
        target: Detection,
        linear_x: float,
    ) -> str:
        if target.depth_m is not None:
            return (
                f"Approaching {label_for_log}: depth={target.depth_m:.2f}m, "
                f"linear_x={linear_x:.3f}m/s"
            )
        return (
            f"Approaching {label_for_log}: bbox_height_ratio="
            f"{target.bbox_height_ratio():.2f}, linear_x={linear_x:.3f}m/s"
        )

    # ============================================================
    # Arm sequences
    # ============================================================

    def adaptive_grip_enabled(self) -> bool:
        return self.grip_mode == "adaptive_stall"

    def publish_pick_sequence(self, bear_kind: str) -> bool:
        if self.adaptive_grip_enabled():
            return self.publish_adaptive_probe_sequence(bear_kind)

        self.held_gripper_deg = self.close_angle_for_kind(bear_kind)
        return self.publish_arm_sequence(
            self.make_pick_sequence(bear_kind),
            f"pick {bear_kind}",
        )

    def publish_place_sequence(self, bear_kind: str) -> bool:
        return self.publish_arm_sequence(
            self.make_place_sequence(bear_kind),
            f"place {bear_kind}",
        )

    def make_pick_sequence(
        self,
        bear_kind: str,
    ) -> List[Tuple[str, float, float, float, float]]:
        close_deg = self.close_angle_for_kind(bear_kind)
        return [
            (
                "pick_down_open",
                self.arm1_down_deg,
                self.arm2_down_deg,
                self.gripper_open_deg,
                1.0,
            ),
            (
                "pick_close",
                self.arm1_down_deg,
                self.arm2_down_deg,
                close_deg,
                2.5,
            ),
            (
                "pick_lift_hold",
                self.arm1_lift_deg,
                self.arm2_lift_deg,
                close_deg,
                4.0,
            ),
        ]

    def make_place_sequence(
        self,
        bear_kind: str,
    ) -> List[Tuple[str, float, float, float, float]]:
        close_deg = self.hold_angle_for_place(bear_kind)
        return [
            ("place_down_hold", self.arm1_down_deg, self.arm2_down_deg, close_deg, 1.0),
            ("place_release", self.arm1_down_deg, self.arm2_down_deg, self.gripper_open_deg, 2.5),
            ("place_lift_open", self.arm1_lift_deg, self.arm2_lift_deg, self.gripper_open_deg, 4.0),
        ]

    def make_adaptive_probe_sequence(
        self,
    ) -> List[Tuple[str, float, float, float, float]]:
        return [
            (
                "adaptive_down_open",
                self.arm1_down_deg,
                self.arm2_down_deg,
                self.gripper_open_deg,
                1.0,
            ),
            (
                "adaptive_probe_close",
                self.arm1_down_deg,
                self.arm2_down_deg,
                self.adaptive_probe_close_deg,
                2.5,
            ),
        ]

    def make_adaptive_lift_sequence(
        self,
        hold_gripper_deg: float,
    ) -> List[Tuple[str, float, float, float, float]]:
        return [
            (
                "adaptive_lift_hold",
                self.arm1_lift_deg,
                self.arm2_lift_deg,
                hold_gripper_deg,
                1.5,
            )
        ]

    def publish_adaptive_probe_sequence(self, bear_kind: str) -> bool:
        self.held_bear_kind = bear_kind
        self.held_gripper_deg = None
        self.adaptive_grip_start_sec = self.now_sec()
        self.adaptive_stable_since_sec = 0.0
        self.last_adaptive_gripper_deg = None

        ok = self.publish_arm_sequence(
            self.make_adaptive_probe_sequence(),
            f"adaptive probe grip {bear_kind}",
        )
        if ok:
            self.get_logger().info(
                "Adaptive grip probe started. Waiting for gripper anti-stall "
                "and /joint_states feedback."
            )
        return ok

    def handle_adaptive_grip_wait(self) -> None:
        self.stop_base("adaptive grip running")

        now_sec = self.now_sec()
        elapsed = now_sec - self.adaptive_grip_start_sec
        ready_time_sec = self.action_done_time_sec + self.adaptive_close_wait_sec
        gripper_deg = self.current_gripper_deg()

        if self.dry_run:
            if now_sec < ready_time_sec:
                return
            self.finish_adaptive_grip(
                self.adaptive_fallback_hold_deg,
                "dry-run fallback hold angle",
            )
            return

        if gripper_deg is not None:
            self.update_adaptive_stability(gripper_deg)
            stable_elapsed = now_sec - self.adaptive_stable_since_sec
            if elapsed >= self.adaptive_max_wait_sec and now_sec >= ready_time_sec:
                self.finish_adaptive_grip(
                    gripper_deg,
                    "adaptive max wait reached with latest gripper feedback",
                )
                return

            if (
                now_sec >= ready_time_sec
                and self.adaptive_stable_since_sec > 0.0
                and stable_elapsed >= self.adaptive_gripper_stable_time_sec
            ):
                self.finish_adaptive_grip(
                    gripper_deg,
                    "stable /joint_states gripper feedback",
                )
                return

            self.log_every(
                "adaptive_grip_wait",
                "info",
                f"Adaptive grip waiting: gripper={gripper_deg:.1f}deg, "
                f"stable_for={max(0.0, stable_elapsed):.2f}s",
                0.8,
            )
            return

        if elapsed < self.adaptive_max_wait_sec:
            self.log_every(
                "adaptive_no_gripper_feedback",
                "warn",
                "Waiting for gripper_joint feedback on /joint_states.",
                0.8,
            )
            return

        self.finish_adaptive_grip(
            self.adaptive_fallback_hold_deg,
            "fallback after missing gripper feedback",
        )

    def update_adaptive_stability(self, gripper_deg: float) -> None:
        now_sec = self.now_sec()
        if self.last_adaptive_gripper_deg is None:
            self.last_adaptive_gripper_deg = gripper_deg
            self.adaptive_stable_since_sec = now_sec
            return

        delta = abs(gripper_deg - self.last_adaptive_gripper_deg)
        self.last_adaptive_gripper_deg = gripper_deg
        if delta > self.adaptive_gripper_stable_epsilon_deg:
            self.adaptive_stable_since_sec = now_sec

    def finish_adaptive_grip(self, hold_gripper_deg: float, reason: str) -> None:
        self.held_gripper_deg = hold_gripper_deg
        self.get_logger().info(
            f"Adaptive grip hold angle selected: {hold_gripper_deg:.1f}deg "
            f"({reason})."
        )
        if self.publish_arm_sequence(
            self.make_adaptive_lift_sequence(hold_gripper_deg),
            "adaptive lift hold",
        ):
            self.transition(AutoPickState.PICK_WAIT)

    def publish_arm_sequence(
        self,
        sequence: Sequence[Tuple[str, float, float, float, float]],
        action_name: str,
    ) -> bool:
        if self.require_arm_subscriber and not self.dry_run:
            if self.arm_pub.get_subscription_count() <= 0:
                self.log_every(
                    "no_arm_subscriber",
                    "error",
                    f"No subscriber found for {self.trajectory_topic}. "
                    "Start kros_car first.",
                    2.0,
                )
                return False

        msg = self.build_arm_trajectory(sequence)

        final_time = sequence[-1][-1]
        self.action_done_time_sec = (
            self.now_sec() + final_time + self.arm_action_extra_wait_sec
        )

        self.get_logger().info(
            f"Publishing arm sequence: {action_name}, "
            f"duration={final_time:.1f}s"
        )
        self.print_sequence(sequence)

        if self.dry_run:
            self.get_logger().warn("dry_run=true. Arm trajectory not published.")
            return True

        self.arm_pub.publish(msg)
        self.debug_log(f"Published arm trajectory with {len(msg.points)} point(s).")
        return True

    def build_arm_trajectory(
        self,
        sequence: Sequence[Tuple[str, float, float, float, float]],
    ) -> JointTrajectory:
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = ARM_JOINT_NAMES

        previous_time = -1.0
        for name, arm1_deg, arm2_deg, gripper_deg, time_from_start in sequence:
            if time_from_start <= previous_time:
                raise ValueError(
                    f"Trajectory time is not increasing at {name}: "
                    f"{time_from_start:.2f}s <= {previous_time:.2f}s"
                )
            previous_time = time_from_start

            self.validate_arm_step(name, arm1_deg, arm2_deg)

            point = JointTrajectoryPoint()
            point.positions = [
                deg_to_rad(arm1_deg),
                deg_to_rad(arm2_deg),
                deg_to_rad(gripper_deg),
            ]
            point.time_from_start = sec_to_duration(time_from_start)
            msg.points.append(point)

            self.debug_log(
                f"trajectory point {name}: "
                f"rad=[{point.positions[0]:.4f}, "
                f"{point.positions[1]:.4f}, {point.positions[2]:.4f}], "
                f"t={time_from_start:.2f}s"
            )

        return msg

    def close_angle_for_kind(self, bear_kind: str) -> float:
        if bear_kind == "hard":
            return self.gripper_close_hard_deg
        return self.gripper_close_soft_deg

    def hold_angle_for_place(self, bear_kind: str) -> float:
        if self.held_gripper_deg is not None:
            return self.held_gripper_deg
        return self.close_angle_for_kind(bear_kind)

    def current_gripper_deg(self) -> Optional[float]:
        value = self.latest_joint_map.get("gripper_joint")
        if value is None:
            return None
        return rad_to_deg(value)

    def print_sequence(
        self,
        sequence: Sequence[Tuple[str, float, float, float, float]],
    ) -> None:
        for name, arm1_deg, arm2_deg, gripper_deg, sec in sequence:
            self.get_logger().info(
                f"  {name}: t={sec:.1f}s, "
                f"arm_1={arm1_deg:.1f}deg, "
                f"arm_2={arm2_deg:.1f}deg, "
                f"gripper={gripper_deg:.1f}deg"
            )

    # ============================================================
    # Detection selection
    # ============================================================

    def find_best_bear(self) -> Tuple[Optional[Detection], str]:
        candidates: List[Tuple[Detection, str]] = []
        for detection in self.fresh_detections():
            label = detection.label
            if label in self.soft_bear_labels:
                candidates.append((detection, "soft"))
            elif label in self.hard_bear_labels:
                candidates.append((detection, "hard"))
            elif label in self.generic_bear_labels:
                candidates.append((detection, self.default_bear_kind))

        if not candidates:
            return None, self.default_bear_kind

        candidates.sort(key=lambda item: item[0].confidence, reverse=True)
        return candidates[0]

    def find_best_place(self) -> Optional[Detection]:
        candidates = [
            detection
            for detection in self.fresh_detections()
            if detection.label in self.place_labels
        ]
        if not candidates:
            return None
        candidates.sort(key=lambda detection: detection.confidence, reverse=True)
        return candidates[0]

    def fresh_detections(self) -> Iterable[Detection]:
        now_sec = self.now_sec()
        for detection in self.latest_detections:
            if now_sec - detection.stamp_sec <= self.detection_timeout_sec:
                yield detection

    # ============================================================
    # ROS I/O helpers
    # ============================================================

    def publish_base_cmd(self, linear_x: float, angular_z: float, reason: str) -> None:
        linear_x = clamp(linear_x, -self.max_linear_speed, self.max_linear_speed)
        angular_z = clamp(angular_z, -self.max_angular_speed, self.max_angular_speed)

        if self.dry_run:
            self.log_every(
                f"dry_cmd_{reason}",
                "info",
                f"[dry-run] cmd_vel {reason}: "
                f"linear_x={linear_x:.3f}, angular_z={angular_z:.3f}",
                1.0,
            )
            return

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = linear_x
        msg.twist.angular.z = angular_z
        self.cmd_vel_pub.publish(msg)
        self.debug_log(
            f"published cmd_vel {reason}: "
            f"linear_x={linear_x:.3f}, angular_z={angular_z:.3f}"
        )

    def stop_base(self, reason: str) -> None:
        self.publish_base_cmd(0.0, 0.0, f"stop: {reason}")

    def search_or_stop(self, log_message: str) -> None:
        self.log_every("search_wait", "info", log_message, 2.0)
        if self.enable_search_motion:
            self.publish_base_cmd(0.0, self.search_angular_speed, "search")
        else:
            self.stop_base("waiting for detection")

    def joint_state_callback(self, msg: JointState) -> None:
        self.latest_joint_map = {
            name: position for name, position in zip(msg.name, msg.position)
        }
        if self.debug:
            found = [
                f"{name}={self.latest_joint_map[name]:.4f}"
                for name in ARM_JOINT_NAMES
                if name in self.latest_joint_map
            ]
            if found:
                self.log_every(
                    "debug_joint_states",
                    "info",
                    "[DEBUG] joint_states: " + ", ".join(found),
                    1.0,
                )

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def log_every(self, key: str, level: str, message: str, period_sec: float) -> None:
        now = time.monotonic()
        last = self.last_log_time.get(key, 0.0)
        if now - last < period_sec:
            return
        self.last_log_time[key] = now

        logger = self.get_logger()
        if level == "debug":
            logger.debug(message)
        elif level == "warn":
            logger.warn(message)
        elif level == "error":
            logger.error(message)
        else:
            logger.info(message)

    def debug_log(self, message: str) -> None:
        if self.debug:
            self.get_logger().info(f"[DEBUG] {message}")

    def print_debug_configuration(self) -> None:
        self.get_logger().info(
            "[DEBUG] config: "
            f"dry_run={self.dry_run}, self_check={self.self_check}, "
            f"grip_mode={self.grip_mode}, "
            f"min_confidence={self.min_confidence:.2f}, "
            f"center_tolerance_px={self.center_tolerance_px:.1f}, "
            f"target_distance_bear_m={self.target_distance_bear_m:.2f}, "
            f"target_distance_place_m={self.target_distance_place_m:.2f}"
        )
        self.get_logger().info(
            "[DEBUG] adaptive grip: "
            f"probe_close={self.adaptive_probe_close_deg:.1f}deg, "
            f"probe_min={self.adaptive_probe_min_deg:.1f}deg, "
            f"close_wait={self.adaptive_close_wait_sec:.1f}s, "
            f"max_wait={self.adaptive_max_wait_sec:.1f}s, "
            f"stable_epsilon={self.adaptive_gripper_stable_epsilon_deg:.1f}deg, "
            f"stable_time={self.adaptive_gripper_stable_time_sec:.1f}s, "
            f"fallback={self.adaptive_fallback_hold_deg:.1f}deg"
        )
        self.get_logger().info(
            "[DEBUG] labels: "
            f"soft={sorted(self.soft_bear_labels)}, "
            f"hard={sorted(self.hard_bear_labels)}, "
            f"generic={sorted(self.generic_bear_labels)}, "
            f"place={sorted(self.place_labels)}"
        )

    def format_detection_list(self, detections: Sequence[Detection]) -> str:
        if not detections:
            return "none"
        parts = []
        for detection in detections:
            depth = "None" if detection.depth_m is None else f"{detection.depth_m:.2f}"
            parts.append(
                f"{detection.label}(conf={detection.confidence:.2f}, "
                f"center=({detection.center_x:.1f},{detection.center_y:.1f}), "
                f"bbox=({detection.bbox_width:.1f}x{detection.bbox_height:.1f}), "
                f"depth={depth})"
            )
        return "; ".join(parts)

    # ============================================================
    # Self-check helpers
    # ============================================================

    def run_self_check(self) -> bool:
        results: List[Tuple[str, str, str]] = []

        def record(name: str, status: str, detail: str) -> None:
            results.append((name, status, detail))
            log_message = f"[SELF-CHECK] {status}: {name} - {detail}"
            if status == "FAIL":
                self.get_logger().error(log_message)
            elif status == "WARN":
                self.get_logger().warn(log_message)
            else:
                self.get_logger().info(log_message)

        self.get_logger().info("========== Bear Auto Pick Self Check ==========")

        try:
            self.validate_arm_limits()
            record("arm angle limits", "PASS", "all configured arm angles are safe")
        except Exception as exc:
            record("arm angle limits", "FAIL", str(exc))

        self.self_check_topics(record)
        self.self_check_yolo_parser(record)
        self.self_check_detection_selection(record)
        self.self_check_distance_control(record)
        self.self_check_arm_trajectories(record)
        self.self_check_adaptive_grip(record)

        fail_count = sum(1 for _, status, _ in results if status == "FAIL")
        warn_count = sum(1 for _, status, _ in results if status == "WARN")

        self.get_logger().info(
            "========== Self Check Summary: "
            f"{len(results) - fail_count - warn_count} PASS, "
            f"{warn_count} WARN, {fail_count} FAIL =========="
        )

        if fail_count == 0:
            self.get_logger().info("Self check passed.")
            return True

        self.get_logger().error("Self check failed. Fix FAIL items before running.")
        return False

    def self_check_topics(self, record) -> None:
        topic_values = {
            "detection_topic": self.detection_topic,
            "cmd_vel_topic": self.cmd_vel_topic,
            "trajectory_topic": self.trajectory_topic,
            "joint_state_topic": self.joint_state_topic,
        }
        empty_topics = [name for name, value in topic_values.items() if not value]
        if empty_topics:
            record("topic names", "FAIL", f"empty topic(s): {empty_topics}")
        else:
            record("topic names", "PASS", str(topic_values))

        graph_checks = [
            ("YOLO publishers", self.detection_topic, "publisher"),
            ("base subscribers", self.cmd_vel_topic, "subscriber"),
            ("arm subscribers", self.trajectory_topic, "subscriber"),
            ("joint state publishers", self.joint_state_topic, "publisher"),
        ]
        for name, topic, direction in graph_checks:
            if direction == "publisher":
                count = len(self.get_publishers_info_by_topic(topic))
            else:
                count = len(self.get_subscriptions_info_by_topic(topic))

            if count > 0:
                record(name, "PASS", f"{count} live {direction}(s) on {topic}")
            elif self.self_check_require_live_topics:
                record(name, "FAIL", f"no live {direction} found on {topic}")
            else:
                record(
                    name,
                    "WARN",
                    f"no live {direction} found on {topic}; "
                    "this is OK if kros_car/YOLO is not running yet",
                )

    def self_check_yolo_parser(self, record) -> None:
        payload = {
            "image_width": 1280,
            "image_height": 720,
            "detections": [
                {
                    "label": "Soft_Bear",
                    "confidence": 0.92,
                    "center_x": 640,
                    "center_y": 360,
                    "bbox_width": 260,
                    "bbox_height": 320,
                    "depth_m": 0.45,
                },
                {
                    "class": "place_zone",
                    "confidence": 0.95,
                    "bbox": [350, 180, 420, 280],
                },
                {
                    "class": "hard_bear",
                    "confidence": 0.10,
                    "bbox": [0, 0, 100, 100],
                },
            ],
        }

        detections = self.parse_yolo_payload(payload)
        labels = [detection.label for detection in detections]
        if labels == ["soft_bear", "place_zone"]:
            record("YOLO JSON parser", "PASS", f"parsed labels={labels}")
        else:
            record("YOLO JSON parser", "FAIL", f"unexpected labels={labels}")

    def self_check_detection_selection(self, record) -> None:
        self.latest_detections = self.parse_yolo_payload(
            {
                "image_width": 1280,
                "image_height": 720,
                "detections": [
                    {
                        "label": "soft_bear",
                        "confidence": 0.80,
                        "bbox": [500, 220, 260, 300],
                    },
                    {
                        "label": "hard_bear",
                        "confidence": 0.91,
                        "bbox": [520, 220, 260, 300],
                    },
                    {
                        "label": "place_zone",
                        "confidence": 0.90,
                        "bbox": [350, 180, 420, 280],
                    },
                ],
            }
        )
        bear, bear_kind = self.find_best_bear()
        place = self.find_best_place()

        if bear and bear.label == "hard_bear" and bear_kind == "hard":
            record(
                "bear selector",
                "PASS",
                f"selected {bear.label} as {bear_kind}",
            )
        else:
            record("bear selector", "FAIL", f"selected bear={bear}, kind={bear_kind}")

        if place and place.label == "place_zone":
            record("place selector", "PASS", "selected place_zone")
        else:
            record("place selector", "FAIL", f"selected place={place}")

    def self_check_distance_control(self, record) -> None:
        far_detection = Detection(
            label="soft_bear",
            confidence=0.9,
            center_x=self.image_width / 2.0,
            center_y=self.image_height / 2.0,
            bbox_width=260.0,
            bbox_height=300.0,
            image_width=self.image_width,
            image_height=self.image_height,
            depth_m=self.target_distance_bear_m + 0.20,
            stamp_sec=self.now_sec(),
        )
        speed = self.compute_linear_speed(
            far_detection,
            self.target_distance_bear_m,
            self.bear_bbox_height_ratio,
        )
        if speed is not None and speed > 0.0:
            record("distance control forward", "PASS", f"linear_x={speed:.3f}")
        else:
            record("distance control forward", "FAIL", f"linear_x={speed}")

        close_detection = Detection(
            label="soft_bear",
            confidence=0.9,
            center_x=self.image_width / 2.0,
            center_y=self.image_height / 2.0,
            bbox_width=260.0,
            bbox_height=300.0,
            image_width=self.image_width,
            image_height=self.image_height,
            depth_m=self.target_distance_bear_m,
            stamp_sec=self.now_sec(),
        )
        speed = self.compute_linear_speed(
            close_detection,
            self.target_distance_bear_m,
            self.bear_bbox_height_ratio,
        )
        if speed is None:
            record("distance control arrived", "PASS", "target distance accepted")
        else:
            record("distance control arrived", "FAIL", f"linear_x={speed}")

    def self_check_arm_trajectories(self, record) -> None:
        checks = [
            ("pick soft trajectory", self.make_pick_sequence("soft"), 3),
            ("pick hard trajectory", self.make_pick_sequence("hard"), 3),
            ("place soft trajectory", self.make_place_sequence("soft"), 3),
            ("adaptive probe trajectory", self.make_adaptive_probe_sequence(), 2),
            (
                "adaptive lift trajectory",
                self.make_adaptive_lift_sequence(self.adaptive_fallback_hold_deg),
                1,
            ),
        ]

        for name, sequence, expected_points in checks:
            try:
                msg = self.build_arm_trajectory(sequence)
                if msg.joint_names != ARM_JOINT_NAMES:
                    record(name, "FAIL", f"wrong joint names: {msg.joint_names}")
                    continue
                if len(msg.points) != expected_points:
                    record(name, "FAIL", f"point count={len(msg.points)}")
                    continue
                record(name, "PASS", f"{len(msg.points)} point(s) generated")
            except Exception as exc:
                record(name, "FAIL", str(exc))

    def self_check_adaptive_grip(self, record) -> None:
        try:
            self.validate_adaptive_grip_settings()
        except Exception as exc:
            record("adaptive grip settings", "FAIL", str(exc))
            return

        if self.grip_mode == "adaptive_stall":
            record(
                "adaptive grip mode",
                "PASS",
                "adaptive_stall enabled; /joint_states gripper feedback is required",
            )
        else:
            record(
                "adaptive grip mode",
                "PASS",
                "fixed mode enabled; adaptive_stall is available via grip_mode",
            )

    def validate_arm_step(self, name: str, arm1_deg: float, arm2_deg: float) -> None:
        if arm1_deg < ARM1_MIN_DEG or arm1_deg > ARM1_MAX_DEG:
            raise ValueError(
                f"{name}: arm_1={arm1_deg:.1f}deg is outside "
                f"{ARM1_MIN_DEG:.1f}deg~{ARM1_MAX_DEG:.1f}deg"
            )
        if arm2_deg < ARM2_MIN_DEG or arm2_deg > ARM2_MAX_DEG:
            raise ValueError(
                f"{name}: arm_2={arm2_deg:.1f}deg is outside "
                f"{ARM2_MIN_DEG:.1f}deg~{ARM2_MAX_DEG:.1f}deg"
            )

    def validate_arm_limits(self) -> None:
        checks = [
            ("arm1_down_deg", self.arm1_down_deg, ARM1_MIN_DEG, ARM1_MAX_DEG),
            ("arm1_lift_deg", self.arm1_lift_deg, ARM1_MIN_DEG, ARM1_MAX_DEG),
            ("arm2_down_deg", self.arm2_down_deg, ARM2_MIN_DEG, ARM2_MAX_DEG),
            ("arm2_lift_deg", self.arm2_lift_deg, ARM2_MIN_DEG, ARM2_MAX_DEG),
        ]
        for name, value, low, high in checks:
            if value < low or value > high:
                raise ValueError(
                    f"{name}={value:.1f}deg is outside "
                    f"{low:.1f}deg~{high:.1f}deg."
                )

    def validate_adaptive_grip_settings(self) -> None:
        if self.adaptive_probe_min_deg < 0.0 or self.adaptive_probe_min_deg > 240.0:
            raise ValueError(
                "adaptive_probe_min_deg must be within 0deg~240deg. "
                f"Current value={self.adaptive_probe_min_deg:.1f}deg."
            )
        if self.adaptive_probe_close_deg < 0.0 or self.adaptive_probe_close_deg > 240.0:
            raise ValueError(
                "adaptive_probe_close_deg must be within 0deg~240deg. "
                f"Current value={self.adaptive_probe_close_deg:.1f}deg."
            )
        if self.adaptive_probe_close_deg < self.adaptive_probe_min_deg:
            raise ValueError(
                "adaptive_probe_close_deg must not be smaller than "
                "adaptive_probe_min_deg after clamping. "
                f"close={self.adaptive_probe_close_deg:.1f}deg, "
                f"min={self.adaptive_probe_min_deg:.1f}deg."
            )
        if self.adaptive_fallback_hold_deg < 0.0 or self.adaptive_fallback_hold_deg > 240.0:
            raise ValueError(
                "adaptive_fallback_hold_deg must be within 0deg~240deg. "
                f"Current value={self.adaptive_fallback_hold_deg:.1f}deg."
            )
        if self.adaptive_max_wait_sec <= 0.0:
            raise ValueError("adaptive_max_wait_sec must be greater than 0.")
        if self.adaptive_close_wait_sec < 0.0:
            raise ValueError("adaptive_close_wait_sec must be non-negative.")
        if self.adaptive_gripper_stable_time_sec < 0.0:
            raise ValueError("adaptive_gripper_stable_time_sec must be non-negative.")
        if self.adaptive_gripper_stable_epsilon_deg <= 0.0:
            raise ValueError("adaptive_gripper_stable_epsilon_deg must be greater than 0.")


def main() -> int:
    rclpy.init()
    node = BearAutoPickNode()
    exit_code = 0

    try:
        if node.self_check:
            exit_code = 0 if node.run_self_check() else 1
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted by user.")
    finally:
        node.stop_base("shutdown")
        node.destroy_node()
        rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
