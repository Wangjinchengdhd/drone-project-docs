"""Uncalibrated desk-bench adapter. Never enables or configures PX4 EKF."""

from collections import Counter
import math
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry, TimesyncStatus
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from .core import Gate, Limits


class BenchBridge(Node):
    def __init__(self):
        super().__init__("px4_bench_odom_bridge")

        def fixed(name, value):
            return self.declare_parameter(
                name, value, ParameterDescriptor(read_only=True)
            ).value

        bench = fixed("bench", False)
        acknowledge = fixed("acknowledge_uncalibrated", False)
        if bench and not acknowledge:
            raise ValueError("bench requires acknowledge_uncalibrated:=true; keep EKF disabled")
        input_topic = fixed("input_topic", "/Odometry")
        expected_parent = fixed("expected_parent", "camera_init")
        expected_child = fixed("expected_child", "body")
        max_age = fixed("max_age_s", 0.25)
        max_gap = fixed("max_gap_s", 1.0)
        max_step = fixed("max_position_step_m", 0.30)
        max_angle = fixed("max_attitude_step_deg", 20.0)
        position_variance = fixed("position_variance_m2", 0.25)
        orientation_variance = fixed("orientation_variance_rad2", math.radians(20.0) ** 2)
        for name, value in (
            ("max_age_s", max_age), ("max_gap_s", max_gap),
            ("max_position_step_m", max_step), ("max_attitude_step_deg", max_angle),
            ("position_variance_m2", position_variance),
            ("orientation_variance_rad2", orientation_variance),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + " must be finite and positive")
        if max_angle > 180:
            raise ValueError("max_attitude_step_deg must not exceed 180")
        if self.get_parameter("use_sim_time").value:
            raise ValueError("bench adapter requires system time, not simulation time")
        self.declare_parameter("rearm_epoch", 0)
        self.add_on_set_parameters_callback(self.validate_parameters)
        self.gate = Gate(Limits(max_age_s=max_age, max_gap_s=max_gap,
                                max_position_step_m=max_step,
                                max_attitude_step_rad=math.radians(max_angle)))
        self.expected_frames = (expected_parent, expected_child)
        self.position_variance = position_variance
        self.orientation_variance = orientation_variance
        self.max_age = max_age
        self.counts = Counter()
        self.last_good_monotonic = None
        self.last_good_ros_ns = None
        self.started_monotonic = time.monotonic()
        self.last_summary = self.started_monotonic
        self.watchdog_reported = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.shadow = self.create_publisher(
            VehicleOdometry, "/bench/shadow/vehicle_visual_odometry", qos
        )
        self.output = self.create_publisher(
            VehicleOdometry, "/fmu/in/vehicle_visual_odometry", qos
        ) if bench else None
        # 订阅 PX4 timesync，把主机 epoch 时间戳转换到 PX4 hrt 域（time since system start）。
        # estimated_offset = PX4_time - companion_time（负值），故 hrt = epoch + offset。
        self.estimated_offset_us = None
        self.timesync_sub = self.create_subscription(
            TimesyncStatus, "/fmu/out/timesync_status", self.on_timesync, qos)
        self.subscription = self.create_subscription(Odometry, input_topic, self.on_odom, qos)
        self.timer = self.create_timer(0.1, self.watchdog)
        self.get_logger().warning(
            "UNCALIBRATED DESK BENCH ONLY: assumes world up +Z, IMU axes equal "
            "vehicle FLU, zero IMU/body lever arm. Output arbitrary-heading world "
            "FRD (NOT NED), body FRD, wxyz. Fixed variances are NOT calibrated. "
            "Keep EKF external-vision fusion DISABLED; radar and FC are separate. "
            f"mode={'BENCH_FMU_INPUT' if bench else 'SHADOW_ONLY'}"
        )

    def validate_parameters(self, params):
        for p in params:
            if p.name == "rearm_epoch":
                current = self.get_parameter("rearm_epoch").value
                if type(p.value) is not int or p.value <= current:
                    return SetParametersResult(successful=False, reason="rearm_epoch must increase")
            if p.name == "use_sim_time" and p.value:
                return SetParametersResult(successful=False, reason="simulation time forbidden")
        return SetParametersResult(successful=True)

    def reject(self, reason):
        self.counts[reason] += 1
        if self.counts[reason] == 1 or self.counts[reason] % 100 == 0:
            self.get_logger().warning(
                f"REJECT {reason} count={self.counts[reason]} "
                f"reset_counter={self.gate.reset_counter}; no output for rejected sample"
            )

    def on_timesync(self, msg):
        # estimated_offset 缓慢漂移（实测约 37 µs/s），需持续更新。
        self.estimated_offset_us = int(msg.estimated_offset)

    def on_odom(self, msg):
        if self.gate.rearm(self.get_parameter("rearm_epoch").value):
            self.get_logger().warning(
                "EXPLICIT REARM: accepting a new baseline; "
                f"reset_counter={self.gate.reset_counter}. Still not flight qualified."
            )
        if (msg.header.frame_id, msg.child_frame_id) != self.expected_frames:
            self.reject("unexpected_frames")
            return
        stamp = msg.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1000000000:
            self.reject("invalid_ros_stamp")
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        now_ns = self.get_clock().now().nanoseconds
        accepted, reason = self.gate.accept(
            stamp.sec * 1000000000 + stamp.nanosec, now_ns,
            (p.x, p.y, p.z), (q.x, q.y, q.z, q.w), msg.pose.covariance,
        )
        if accepted is None:
            self.reject(reason)
            return
        if self.estimated_offset_us is None:
            # 时间基准未知时宁可不发布，也不把错误时间域的数据发给 PX4。
            self.reject("no_timesync_offset")
            return
        out = VehicleOdometry()
        # 转换到 PX4 hrt 域（time since system start）：hrt = epoch + estimated_offset。
        # XRCE-DDS 只传输字节、不改消息内容，epoch→hrt 转换必须在这里完成。
        out.timestamp = now_ns // 1000 + self.estimated_offset_us
        out.timestamp_sample = accepted.sample_us + self.estimated_offset_us
        out.pose_frame = VehicleOdometry.POSE_FRAME_FRD
        out.position = list(accepted.position)
        out.q = list(accepted.quaternion_wxyz)
        out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_UNKNOWN
        out.velocity = [math.nan] * 3
        out.angular_velocity = [math.nan] * 3
        out.velocity_variance = [math.nan] * 3
        out.position_variance = [self.position_variance] * 3
        out.orientation_variance = [self.orientation_variance] * 3
        out.reset_counter = accepted.reset_counter
        out.quality = 0  # Unknown quality; do not invent confidence.
        self.shadow.publish(out)
        if self.output is not None:
            self.output.publish(out)
        self.last_good_monotonic = time.monotonic()
        self.last_good_ros_ns = now_ns
        self.watchdog_reported = False
        self.counts["accepted"] += 1

    def watchdog(self):
        now = time.monotonic()
        baseline = self.last_good_monotonic or self.started_monotonic
        ros_ns = self.get_clock().now().nanoseconds
        if (self.last_good_ros_ns is not None and ros_ns < self.last_good_ros_ns
                and not self.gate.latched):
            _, reason = self.gate.discontinuity("host_clock_regression")
            self.reject(reason)
        if now - baseline > self.max_age and not self.watchdog_reported:
            self.get_logger().warning("STALE/NO VALID INPUT: output remains silent; no replay or heartbeat")
            self.watchdog_reported = True
        if now - self.last_summary >= 5:
            self.get_logger().info(
                f"COUNTS {dict(self.counts)} reset_counter={self.gate.reset_counter} "
                f"latched={self.gate.latched} bench={self.output is not None}"
            )
            self.last_summary = now


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BenchBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
