#!/usr/bin/env python3
"""
Direct bear pick controller.

This version does not use YOLO, navigation, camera processing, or base motion.
The operator places the bear in the gripper workspace first, then this node
publishes one arm trajectory: down/open -> close -> lift/hold.
"""

import json
import math
import time
from dataclasses import dataclass
from enum import Enum
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


ARM_JOINT_NAMES = [
    "arm_1_joint",
    "arm_2_joint",
    "gripper_joint",
]

ARM1_MIN_DEG = 30.0
ARM1_MAX_DEG = 210.0
ARM2_MIN_DEG = 0.0
ARM2_MAX_DEG = 240.0

# Copied from arm_gripper_sequence.py.
DEFAULT_ARM1_DOWN_DEG = 143.0
DEFAULT_ARM2_DOWN_DEG = 126.0
DEFAULT_ARM1_LIFT_DEG = 143.0
DEFAULT_ARM2_LIFT_DEG = 69.0
DEFAULT_GRIPPER_OPEN_DEG = 189.0
DEFAULT_GRIPPER_CLOSE_SOFT_DEG = 144.5
DEFAULT_GRIPPER_CLOSE_HARD_DEG = 138.0


class PickState(str, Enum):
    WAITING = "WAITING"
    READY_TO_PICK = "READY_TO_PICK"
    PUBLISHING = "PUBLISHING"
    PICK_WAIT = "PICK_WAIT"
    HOLDING_BEAR = "HOLDING_BEAR"
    ERROR = "ERROR"


@dataclass
class SequenceStepDeg:
    name: str
    arm1_deg: float
    arm2_deg: float
    gripper_deg: float
    time_from_start: float


def deg_to_rad(deg: float) -> float:
    return deg * math.pi / 180.0


def sec_to_duration(sec_float: float) -> Duration:
    sec = int(sec_float)
    nanosec = int((sec_float - sec) * 1e9)
    return Duration(sec=sec, nanosec=nanosec)


def clamp_bear_kind(value: str) -> str:
    normalized = str(value or "").strip().lower()
    if normalized in {"soft", "soft_bear", "bear_soft"}:
        return "soft"
    if normalized in {"hard", "hard_bear", "bear_hard"}:
        return "hard"
    return "soft"


class DirectBearPickNode(Node):
    def __init__(self) -> None:
        super().__init__("direct_bear_pick_node")

        self.declare_parameters(
            namespace="",
            parameters=[
                # CHECK CAREFULLY - ARM CONTROLLER TOPICS
                ("trajectory_topic", "/arm_controller/joint_trajectory"),
                ("joint_state_topic", "/joint_states"),
                ("command_topic", "/direct_bear_pick/start"),
                ("status_topic", "/direct_bear_pick/status"),
                # MODIFY HERE - DIRECT PICK MODE
                ("auto_start", True),
                ("startup_delay_sec", 2.0),
                ("bear_kind", "soft"),
                ("dry_run", True),
                ("debug", False),
                ("self_check", False),
                ("self_check_require_live_topics", False),
                ("wait_for_arm_subscriber", True),
                ("arm_subscriber_timeout_sec", 5.0),
                # MODIFY HERE - ARM PICK ANGLES
                ("arm1_down_deg", DEFAULT_ARM1_DOWN_DEG),
                ("arm2_down_deg", DEFAULT_ARM2_DOWN_DEG),
                ("arm1_lift_deg", DEFAULT_ARM1_LIFT_DEG),
                ("arm2_lift_deg", DEFAULT_ARM2_LIFT_DEG),
                ("gripper_open_deg", DEFAULT_GRIPPER_OPEN_DEG),
                ("gripper_close_soft_deg", DEFAULT_GRIPPER_CLOSE_SOFT_DEG),
                ("gripper_close_hard_deg", DEFAULT_GRIPPER_CLOSE_HARD_DEG),
                # Use a negative value to disable override.
                ("close_angle_override_deg", -1.0),
                ("timer_period_sec", 0.1),
                ("status_period_sec", 1.0),
            ],
        )

        self.trajectory_topic = str(self.get_parameter("trajectory_topic").value)
        self.joint_state_topic = str(self.get_parameter("joint_state_topic").value)
        self.command_topic = str(self.get_parameter("command_topic").value)
        self.status_topic = str(self.get_parameter("status_topic").value)

        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.startup_delay_sec = float(self.get_parameter("startup_delay_sec").value)
        self.bear_kind = clamp_bear_kind(str(self.get_parameter("bear_kind").value))
        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.debug = bool(self.get_parameter("debug").value)
        self.self_check = bool(self.get_parameter("self_check").value)
        self.self_check_require_live_topics = bool(
            self.get_parameter("self_check_require_live_topics").value
        )
        self.wait_for_arm_subscriber = bool(
            self.get_parameter("wait_for_arm_subscriber").value
        )
        self.arm_subscriber_timeout_sec = float(
            self.get_parameter("arm_subscriber_timeout_sec").value
        )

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
        self.close_angle_override_deg = float(
            self.get_parameter("close_angle_override_deg").value
        )
        self.status_period_sec = float(self.get_parameter("status_period_sec").value)

        if self.self_check and not self.dry_run:
            self.get_logger().warn(
                "self_check=true forces dry_run=true. No arm command will be sent."
            )
            self.dry_run = True

        self.validate_arm_limits()

        self.arm_pub = self.create_publisher(
            JointTrajectory,
            self.trajectory_topic,
            10,
        )
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.command_sub = self.create_subscription(
            String,
            self.command_topic,
            self.command_callback,
            10,
        )
        self.joint_state_sub = self.create_subscription(
            JointState,
            self.joint_state_topic,
            self.joint_state_callback,
            10,
        )

        self.state = PickState.WAITING
        self.latest_joint_map: Dict[str, float] = {}
        self.last_status_sec = 0.0
        self.start_time_sec = self.now_sec()
        self.action_done_time_sec = 0.0
        self.arm_wait_started_sec = 0.0
        self.pick_requested = False
        self.error_reason = ""
        self.task_id = f"direct_pick_{int(time.time())}"

        timer_period_sec = float(self.get_parameter("timer_period_sec").value)
        self.timer = self.create_timer(timer_period_sec, self.control_loop)

        self.get_logger().info("Direct bear pick node started.")
        self.get_logger().info(f"trajectory_topic={self.trajectory_topic}")
        self.get_logger().info(f"joint_state_topic={self.joint_state_topic}")
        self.get_logger().info(f"command_topic={self.command_topic}")
        self.get_logger().info(f"status_topic={self.status_topic}")
        self.get_logger().info(
            f"auto_start={self.auto_start}, bear_kind={self.bear_kind}, "
            f"dry_run={self.dry_run}"
        )
        if self.dry_run:
            self.get_logger().warn(
                "dry_run=true. The pick trajectory will be logged only."
            )
        if not self.auto_start:
            self.get_logger().info(
                "Waiting for command. Publish 'start', 'soft', or 'hard' to "
                f"{self.command_topic}."
            )

    # ============================================================
    # MODIFY HERE - DIRECT PICK COMMAND INTERFACE
    # ============================================================
    # No YOLO is used in this version. The operator must place the bear in the
    # correct physical position before start.

    def command_callback(self, msg: String) -> None:
        command, bear_kind, close_override = self.parse_command(msg.data)
        if close_override is not None:
            self.close_angle_override_deg = close_override
        if bear_kind:
            self.bear_kind = bear_kind

        if command in {"start", "pick"}:
            if self.state in {PickState.PICK_WAIT, PickState.HOLDING_BEAR}:
                self.get_logger().warn(
                    f"Ignoring start command while state={self.state.value}."
                )
                return
            self.pick_requested = True
            self.transition(PickState.READY_TO_PICK)
            self.get_logger().info(
                f"Pick command accepted. bear_kind={self.bear_kind}, "
                f"close_angle={self.get_close_angle_deg():.1f}deg"
            )
            return

        if command == "reset":
            self.reset_task()
            return

        self.get_logger().warn(f"Unknown command: {msg.data!r}")

    def parse_command(
        self,
        raw_data: str,
    ) -> Tuple[str, Optional[str], Optional[float]]:
        text = str(raw_data or "").strip()
        if not text:
            return "unknown", None, None

        try:
            payload = json.loads(text)
        except json.JSONDecodeError:
            normalized = text.lower()
            if normalized in {"soft", "hard", "soft_bear", "hard_bear"}:
                return "start", clamp_bear_kind(normalized), None
            return normalized, None, None

        if not isinstance(payload, dict):
            return str(payload).strip().lower(), None, None

        command = str(payload.get("command", payload.get("cmd", "start"))).lower()
        bear_kind = payload.get("bear_kind", payload.get("object_type"))
        close_angle = payload.get("close_angle_deg", payload.get("close_angle"))
        close_override = None
        if close_angle is not None:
            try:
                close_override = float(close_angle)
            except (TypeError, ValueError):
                self.get_logger().warn(
                    f"Ignoring invalid close angle override: {close_angle!r}"
                )
        return command, clamp_bear_kind(str(bear_kind)) if bear_kind else None, close_override

    # ============================================================
    # CHECK CAREFULLY - SIMPLE TASK STATE MACHINE
    # ============================================================

    def control_loop(self) -> None:
        self.publish_status()

        if self.state == PickState.WAITING:
            self.handle_waiting()
        elif self.state == PickState.READY_TO_PICK:
            self.handle_ready_to_pick()
        elif self.state == PickState.PICK_WAIT:
            self.handle_pick_wait()
        elif self.state == PickState.HOLDING_BEAR:
            self.log_every(
                "holding",
                "info",
                "Holding bear. The arm remains lifted with the gripper closed.",
                5.0,
            )
        elif self.state == PickState.ERROR:
            self.log_every("error", "error", self.error_reason, 5.0)

    def handle_waiting(self) -> None:
        if self.auto_start and self.now_sec() - self.start_time_sec >= self.startup_delay_sec:
            self.pick_requested = True
            self.transition(PickState.READY_TO_PICK)
            return
        self.log_every(
            "waiting",
            "info",
            "Waiting before direct pick. Confirm the bear is already positioned.",
            3.0,
        )

    def handle_ready_to_pick(self) -> None:
        if not self.pick_requested:
            return

        if not self.dry_run and self.wait_for_arm_subscriber:
            if not self.arm_subscriber_ready():
                if self.arm_wait_started_sec <= 0.0:
                    self.arm_wait_started_sec = self.now_sec()
                    self.get_logger().info(
                        f"Waiting for subscriber on {self.trajectory_topic} ..."
                    )
                elapsed = self.now_sec() - self.arm_wait_started_sec
                if elapsed < self.arm_subscriber_timeout_sec:
                    self.log_every(
                        "wait_arm_subscriber",
                        "warn",
                        f"No subscriber on {self.trajectory_topic} yet.",
                        1.0,
                    )
                    return
                self.fail_task(
                    f"No subscriber on {self.trajectory_topic}; arm controller may not be ready."
                )
                return

        self.transition(PickState.PUBLISHING)
        if not self.publish_pick_sequence():
            return
        self.transition(PickState.PICK_WAIT)

    def handle_pick_wait(self) -> None:
        if self.now_sec() < self.action_done_time_sec:
            return
        self.transition(PickState.HOLDING_BEAR)
        self.get_logger().info("Pick sequence finished. Bear should be lifted and held.")

    def transition(self, new_state: PickState) -> None:
        if self.state == new_state:
            return
        self.get_logger().info(f"State: {self.state.value} -> {new_state.value}")
        self.state = new_state

    def reset_task(self) -> None:
        self.pick_requested = False
        self.error_reason = ""
        self.action_done_time_sec = 0.0
        self.arm_wait_started_sec = 0.0
        self.start_time_sec = self.now_sec()
        self.transition(PickState.WAITING)
        self.get_logger().info("Task reset.")

    def fail_task(self, reason: str) -> None:
        self.error_reason = reason
        self.get_logger().error(reason)
        self.transition(PickState.ERROR)

    # ============================================================
    # MODIFY HERE - ARM PICK SEQUENCE
    # ============================================================

    def get_close_angle_deg(self) -> float:
        if self.close_angle_override_deg >= 0.0:
            return self.close_angle_override_deg
        if self.bear_kind == "hard":
            return self.gripper_close_hard_deg
        return self.gripper_close_soft_deg

    def make_pick_sequence(self) -> List[SequenceStepDeg]:
        close_angle = self.get_close_angle_deg()
        return [
            SequenceStepDeg(
                name="step_1_down_open",
                arm1_deg=self.arm1_down_deg,
                arm2_deg=self.arm2_down_deg,
                gripper_deg=self.gripper_open_deg,
                time_from_start=1.0,
            ),
            SequenceStepDeg(
                name="step_2_close_gripper",
                arm1_deg=self.arm1_down_deg,
                arm2_deg=self.arm2_down_deg,
                gripper_deg=close_angle,
                time_from_start=2.5,
            ),
            SequenceStepDeg(
                name="step_3_lift_hold",
                arm1_deg=self.arm1_lift_deg,
                arm2_deg=self.arm2_lift_deg,
                gripper_deg=close_angle,
                time_from_start=4.0,
            ),
        ]

    def build_arm_trajectory(self, sequence: List[SequenceStepDeg]) -> JointTrajectory:
        self.validate_sequence(sequence)
        msg = JointTrajectory()
        msg.joint_names = list(ARM_JOINT_NAMES)
        for step in sequence:
            point = JointTrajectoryPoint()
            point.positions = [
                deg_to_rad(step.arm1_deg),
                deg_to_rad(step.arm2_deg),
                deg_to_rad(step.gripper_deg),
            ]
            point.time_from_start = sec_to_duration(step.time_from_start)
            msg.points.append(point)
        return msg

    def publish_pick_sequence(self) -> bool:
        sequence = self.make_pick_sequence()
        try:
            msg = self.build_arm_trajectory(sequence)
        except Exception as exc:
            self.fail_task(str(exc))
            return False

        self.print_sequence(sequence)
        self.action_done_time_sec = self.now_sec() + sequence[-1].time_from_start + 0.8

        if self.dry_run:
            self.get_logger().warn(
                "[dry-run] Pick trajectory built but not published. "
                f"bear_kind={self.bear_kind}, close_angle={self.get_close_angle_deg():.1f}deg"
            )
            return True

        self.arm_pub.publish(msg)
        self.get_logger().info(
            f"Published pick trajectory to {self.trajectory_topic}. "
            f"bear_kind={self.bear_kind}, close_angle={self.get_close_angle_deg():.1f}deg"
        )
        return True

    def arm_subscriber_ready(self) -> bool:
        count = self.arm_pub.get_subscription_count()
        if count <= 0:
            return False
        if self.arm_wait_started_sec > 0.0:
            self.get_logger().info(
                f"{self.trajectory_topic} has {count} subscriber(s)."
            )
        self.arm_wait_started_sec = 0.0
        return True

    # ============================================================
    # Debug and status
    # ============================================================

    def joint_state_callback(self, msg: JointState) -> None:
        self.latest_joint_map = {
            name: position for name, position in zip(msg.name, msg.position)
        }
        if self.debug:
            found = [
                f"{name}={self.latest_joint_map[name]:.4f}rad"
                for name in ARM_JOINT_NAMES
                if name in self.latest_joint_map
            ]
            if found:
                self.log_every("joint_debug", "info", "[DEBUG] " + ", ".join(found), 1.0)

    def build_status_payload(self) -> Dict[str, Any]:
        return {
            "state": self.state.value,
            "task_id": self.task_id,
            "bear_kind": self.bear_kind,
            "dry_run": self.dry_run,
            "auto_start": self.auto_start,
            "close_angle_deg": self.get_close_angle_deg(),
            "arm_feedback_seen": all(
                name in self.latest_joint_map for name in ARM_JOINT_NAMES
            ),
            "arm_subscribers": self.arm_pub.get_subscription_count(),
            "error_reason": self.error_reason,
            "stamp_sec": self.now_sec(),
        }

    def publish_status(self, force: bool = False) -> None:
        now_sec = self.now_sec()
        if not force and now_sec - self.last_status_sec < self.status_period_sec:
            return
        self.last_status_sec = now_sec
        payload = self.build_status_payload()
        if self.dry_run:
            self.log_every(
                "dry_status",
                "info",
                f"[dry-run] status {payload}",
                max(1.0, self.status_period_sec),
            )
        self.status_pub.publish(String(data=json.dumps(payload, sort_keys=True)))
        if self.debug:
            self.get_logger().info("[DEBUG STATUS] " + json.dumps(payload, sort_keys=True))

    def print_sequence(self, sequence: List[SequenceStepDeg]) -> None:
        if not self.debug:
            return
        for step in sequence:
            self.get_logger().info(
                "[DEBUG] "
                f"{step.name}: arm1={step.arm1_deg:.1f}deg, "
                f"arm2={step.arm2_deg:.1f}deg, "
                f"gripper={step.gripper_deg:.1f}deg, "
                f"t={step.time_from_start:.1f}s"
            )

    def log_every(self, key: str, level: str, message: str, period_sec: float) -> None:
        now = time.monotonic()
        attr_name = f"_last_log_{key}"
        last = getattr(self, attr_name, 0.0)
        if now - last < period_sec:
            return
        setattr(self, attr_name, now)
        logger = self.get_logger()
        if level == "warn":
            logger.warn(message)
        elif level == "error":
            logger.error(message)
        else:
            logger.info(message)

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    # ============================================================
    # Self-check
    # ============================================================

    def run_self_check(self) -> bool:
        results: List[Tuple[str, str, str]] = []

        def record(name: str, status: str, detail: str) -> None:
            results.append((name, status, detail))
            message = f"[SELF-CHECK] {status}: {name} - {detail}"
            if status == "FAIL":
                self.get_logger().error(message)
            elif status == "WARN":
                self.get_logger().warn(message)
            else:
                self.get_logger().info(message)

        self.get_logger().info("========== Direct Bear Pick Self Check ==========")

        try:
            self.validate_arm_limits()
            record("arm angle limits", "PASS", "configured arm angles are safe")
        except Exception as exc:
            record("arm angle limits", "FAIL", str(exc))

        self.self_check_topics(record)
        self.self_check_command_parser(record)
        self.self_check_trajectories(record)

        fail_count = sum(1 for _, status, _ in results if status == "FAIL")
        warn_count = sum(1 for _, status, _ in results if status == "WARN")
        pass_count = len(results) - fail_count - warn_count
        self.get_logger().info(
            "========== Self Check Summary: "
            f"{pass_count} PASS, {warn_count} WARN, {fail_count} FAIL =========="
        )
        return fail_count == 0

    def self_check_topics(self, record) -> None:
        topics = {
            "trajectory_topic": self.trajectory_topic,
            "joint_state_topic": self.joint_state_topic,
            "command_topic": self.command_topic,
            "status_topic": self.status_topic,
        }
        empty_topics = [name for name, value in topics.items() if not value]
        if empty_topics:
            record("topic names", "FAIL", f"empty topics: {empty_topics}")
        else:
            record("topic names", "PASS", str(topics))

        graph_checks = [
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
                    f"no live {direction} found on {topic}; OK before bringup",
                )

    def self_check_command_parser(self, record) -> None:
        command, bear_kind, close_angle = self.parse_command(
            '{"command":"start","bear_kind":"hard","close_angle_deg":139.5}'
        )
        if command == "start" and bear_kind == "hard" and close_angle == 139.5:
            record("command parser", "PASS", "JSON command parsed")
        else:
            record(
                "command parser",
                "FAIL",
                f"command={command}, bear_kind={bear_kind}, close_angle={close_angle}",
            )

    def self_check_trajectories(self, record) -> None:
        original_kind = self.bear_kind
        original_override = self.close_angle_override_deg
        try:
            for kind in ("soft", "hard"):
                self.bear_kind = kind
                self.close_angle_override_deg = -1.0
                sequence = self.make_pick_sequence()
                msg = self.build_arm_trajectory(sequence)
                if msg.joint_names != ARM_JOINT_NAMES:
                    record(f"{kind} trajectory", "FAIL", f"wrong joints: {msg.joint_names}")
                    continue
                if len(msg.points) != 3:
                    record(f"{kind} trajectory", "FAIL", f"point count={len(msg.points)}")
                    continue
                record(f"{kind} trajectory", "PASS", "3-point lift-hold trajectory")
        except Exception as exc:
            record("trajectory generation", "FAIL", str(exc))
        finally:
            self.bear_kind = original_kind
            self.close_angle_override_deg = original_override

    # ============================================================
    # Validation
    # ============================================================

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

    def validate_sequence(self, sequence: List[SequenceStepDeg]) -> None:
        if not sequence:
            raise ValueError("pick sequence is empty")
        previous_time = -1.0
        for step in sequence:
            if step.time_from_start <= previous_time:
                raise ValueError(f"{step.name}: time_from_start must increase")
            previous_time = step.time_from_start
            if step.arm1_deg < ARM1_MIN_DEG or step.arm1_deg > ARM1_MAX_DEG:
                raise ValueError(f"{step.name}: arm1 out of range")
            if step.arm2_deg < ARM2_MIN_DEG or step.arm2_deg > ARM2_MAX_DEG:
                raise ValueError(f"{step.name}: arm2 out of range")


def main() -> int:
    rclpy.init()
    node = DirectBearPickNode()
    exit_code = 0

    try:
        if node.self_check:
            exit_code = 0 if node.run_self_check() else 1
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
