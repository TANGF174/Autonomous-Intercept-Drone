#!/usr/bin/env python3

"""Camera-LOS proportional navigation for the launched rocket tailsitter.

The node deliberately does not arm, take off, transition, or publish any PX4
setpoint before the launch manager grants ownership.  This keeps the launch
and guidance controllers from writing the same Offboard input concurrently.
"""

from __future__ import annotations

import math
import time
from enum import Enum, auto
from typing import Optional

import rclpy
from px4_msgs.msg import (
    OffboardControlMode,
    SensorGps,
    TrajectorySetpoint,
    VehicleLocalPosition,
    VehicleOdometry,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from uav_common_msg.msg import RectMsg


class GuidanceState(Enum):
    WAIT_LAUNCH = auto()
    LOCKING = auto()
    CLAIMING = auto()
    ACTIVE = auto()


def wrap_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def smoothstep01(value: float) -> float:
    """C1-continuous 0..1 blend used to engage the FOV guard softly."""
    value = clamp(value, 0.0, 1.0)
    return value * value * (3.0 - 2.0 * value)


def clamp_angle_about(value: float, center: float, limit: float) -> float:
    return wrap_pi(center + clamp(wrap_pi(value - center), -limit, limit))


def rotate_body_to_ned(q: list[float], vector: tuple[float, float, float]):
    """Hamilton quaternion rotation, q=(w,x,y,z), body FRD to NED."""
    w, x, y, z = q
    vx, vy, vz = vector
    # R(q) * v. VehicleOdometry documents q as the body-to-world rotation.
    return (
        (1.0 - 2.0 * (y * y + z * z)) * vx
        + 2.0 * (x * y - z * w) * vy
        + 2.0 * (x * z + y * w) * vz,
        2.0 * (x * y + z * w) * vx
        + (1.0 - 2.0 * (x * x + z * z)) * vy
        + 2.0 * (y * z - x * w) * vz,
        2.0 * (x * z - y * w) * vx
        + 2.0 * (y * z + x * w) * vy
        + (1.0 - 2.0 * (x * x + y * y)) * vz,
    )


class RocketVisionPNG(Node):
    def __init__(self) -> None:
        super().__init__("rocket_vision_png")

        self.prefix = str(self._param("px4_topic_prefix", "/fmu")).rstrip("/")
        self.detection_topic = str(self._param("detection_topic", "/camera_detect_result"))
        self.ready_topic = str(
            self._param("guidance_ready_topic", "/rocket_launch/guidance_ready")
        )
        self.claim_service = str(
            self._param("guidance_claim_service", "/rocket_launch/claim_guidance")
        )
        self.target_gps_topic = str(
            self._param("target_gps_topic", "/px4_2/fmu/out/vehicle_gps_position")
        )
        self.target_local_topic = str(
            self._param("target_local_topic", "/px4_2/fmu/out/vehicle_local_position")
        )
        self.target_origin_north = float(self._param("target_origin_north_m", 0.0))
        self.target_origin_east = float(self._param("target_origin_east_m", 40.0))
        self.target_origin_down = float(self._param("target_origin_down_m", 0.0))
        self.enable_truth_gps = bool(self._param("enable_truth_gps", False))

        self.image_width = int(self._param("image_width", 1280))
        self.image_height = int(self._param("image_height", 720))
        self.focal = float(self._param("focal_length_px", 931.5))
        self.use_velocity_frame_camera_los = bool(
            self._param("use_velocity_frame_camera_los", False)
        )
        self.camera_boresight_pitch = math.radians(
            float(self._param("camera_boresight_pitch_deg", 0.0))
        )
        self.confirm_frames = int(self._param("detection_confirm_frames", 8))
        self.max_bbox_area_fraction = float(
            self._param("max_bbox_area_fraction", 0.20)
        )
        self.detection_timeout = float(self._param("detection_timeout_s", 0.35))
        self.lost_continue = float(self._param("lost_continue_s", 1.0))
        self.allow_reacquisition = bool(
            self._param("allow_reacquisition_after_loss", True)
        )

        self.nav_gain = float(self._param("navigation_gain", 3.0))
        self.cruise_speed = float(self._param("cruise_speed_mps", 20.0))
        self.min_speed = float(self._param("min_speed_mps", 17.0))
        self.max_speed = float(self._param("max_speed_mps", 23.0))
        self.terminal_speed = float(self._param("terminal_speed_mps", 17.0))
        self.slowdown_bbox_start = float(
            self._param("slowdown_bbox_start_px", 70.0)
        )
        self.slowdown_bbox_full = float(
            self._param("slowdown_bbox_full_px", 240.0)
        )
        self.max_course_offset = math.radians(
            float(self._param("max_course_los_offset_deg", 40.0))
        )
        self.max_course_rate = math.radians(
            float(self._param("max_course_rate_deg_s", 25.0))
        )
        self.enable_fov_guard = bool(self._param("enable_fov_guard", False))
        self.fov_guard_start_fraction = float(
            self._param("fov_guard_start_fraction", 0.55)
        )
        self.fov_guard_full_fraction = float(
            self._param("fov_guard_full_fraction", 0.85)
        )
        self.fov_guard_kp = float(self._param("fov_guard_kp", 0.55))
        self.fov_guard_kd = float(self._param("fov_guard_kd", 0.18))
        self.fov_guard_rate_limit = math.radians(
            float(self._param("fov_guard_rate_limit_deg_s", 6.0))
        )
        if self.fov_guard_full_fraction <= self.fov_guard_start_fraction:
            raise ValueError(
                "fov_guard_full_fraction must exceed fov_guard_start_fraction"
            )
        self.max_path_angle = math.radians(
            float(self._param("max_flight_path_angle_deg", 20.0))
        )
        self.max_path_rate = math.radians(
            float(self._param("max_flight_path_rate_deg_s", 12.0))
        )
        self.path_lookahead = float(self._param("path_lookahead_m", 55.0))
        self.path_min_altitude = float(
            self._param("path_min_altitude_m", 5.0)
        )
        self.path_max_altitude = float(
            self._param("path_max_altitude_m", 20.0)
        )
        self.path_max_altitude_rate = float(
            self._param("path_max_altitude_rate_mps", 2.0)
        )
        self.rate_hz = float(self._param("control_rate_hz", 30.0))
        self.hit_radius = float(self._param("hit_radius_m", 4.0))

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        ros_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, f"{self.prefix}/in/offboard_control_mode", px4_qos
        )
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, f"{self.prefix}/in/trajectory_setpoint", px4_qos
        )
        self.create_subscription(
            VehicleOdometry,
            f"{self.prefix}/out/vehicle_odometry",
            self._odometry_cb,
            px4_qos,
        )
        self.create_subscription(
            VehicleLocalPosition,
            f"{self.prefix}/out/vehicle_local_position",
            self._local_position_cb,
            px4_qos,
        )
        if self.enable_truth_gps:
            self.create_subscription(
                SensorGps,
                f"{self.prefix}/out/vehicle_gps_position",
                self._self_gps_cb,
                px4_qos,
            )
            self.create_subscription(
                SensorGps, self.target_gps_topic, self._target_gps_cb, px4_qos
            )
            self.create_subscription(
                VehicleLocalPosition,
                self.target_local_topic,
                self._target_local_position_cb,
                px4_qos,
            )
        self.create_subscription(RectMsg, self.detection_topic, self._detection_cb, 10)
        self.create_subscription(Bool, self.ready_topic, self._ready_cb, ros_qos)
        self.claim_client = self.create_client(Trigger, self.claim_service)

        self.state = GuidanceState.WAIT_LAUNCH
        self.launch_ready = False
        self.valid_streak = 0
        self.last_detection_time = 0.0
        self.bbox: Optional[tuple[int, int, int, int]] = None
        self.q: Optional[list[float]] = None
        self.velocity: Optional[tuple[float, float, float]] = None
        self.position_valid = False
        self.self_position: Optional[tuple[float, float, float]] = None
        self.target_position: Optional[tuple[float, float, float]] = None
        self.self_gps: Optional[SensorGps] = None
        self.target_gps: Optional[SensorGps] = None

        self.last_los_az: Optional[float] = None
        self.last_los_el: Optional[float] = None
        self.command_az: Optional[float] = None
        self.command_el: Optional[float] = None
        self.last_update_time: Optional[float] = None
        self.last_image_look_az: Optional[float] = None
        self.image_look_az_rate = 0.0
        self.fov_edge_fraction = 0.0
        self.fov_guard_blend = 0.0
        self.fov_guard_rate = 0.0
        self.speed_command = self.cruise_speed
        self.path_altitude_down: Optional[float] = None
        self.path_last_update_time: Optional[float] = None
        self.claim_future = None
        self.min_distance = math.inf
        self.hit_reported = False
        self._last_log = 0.0
        self._lost_logged = False
        self._terminal_coast = False

        self.timer = self.create_timer(1.0 / max(5.0, self.rate_hz), self._tick)
        self.get_logger().info(
            "火箭视觉PNG就绪：等待GUIDANCE_READY和连续目标检测；"
            "接管后由PNG和温和FOV保护给出连续路径，"
            "PX4/TECS协调滚转、空速和高度"
        )
        if not self.enable_truth_gps:
            self.get_logger().info("真值GPS距离记录已关闭；导引仅使用相机LOS")

    def _param(self, name: str, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _timestamp_us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    def _ready_cb(self, msg: Bool) -> None:
        self.launch_ready = bool(msg.data)
        if self.launch_ready and self.state is GuidanceState.WAIT_LAUNCH:
            self.state = GuidanceState.LOCKING
            self.get_logger().warn("GUIDANCE_READY：等待YOLO连续确认目标")

    def _detection_cb(self, msg: RectMsg) -> None:
        if self._terminal_coast:
            self.bbox = None
            self.valid_streak = 0
            return
        area_fraction = (msg.width * msg.height) / max(
            1, self.image_width * self.image_height
        )
        if (
            msg.width > 0
            and msg.height > 0
            and area_fraction <= self.max_bbox_area_fraction
        ):
            self.bbox = (msg.x, msg.y, msg.width, msg.height)
            self.last_detection_time = time.monotonic()
            self.valid_streak += 1
        else:
            self.bbox = None
            self.valid_streak = 0

    def _odometry_cb(self, msg: VehicleOdometry) -> None:
        if len(msg.q) == 4 and all(math.isfinite(float(v)) for v in msg.q):
            self.q = [float(v) for v in msg.q]

    def _local_position_cb(self, msg: VehicleLocalPosition) -> None:
        self.position_valid = bool(msg.xy_valid and msg.z_valid and msg.v_xy_valid)
        self.velocity = (float(msg.vx), float(msg.vy), float(msg.vz))
        if msg.xy_valid and msg.z_valid:
            self.self_position = (float(msg.x), float(msg.y), float(msg.z))

    def _target_local_position_cb(self, msg: VehicleLocalPosition) -> None:
        if msg.xy_valid and msg.z_valid:
            self.target_position = (
                self.target_origin_north + float(msg.x),
                self.target_origin_east + float(msg.y),
                self.target_origin_down + float(msg.z),
            )

    def _self_gps_cb(self, msg: SensorGps) -> None:
        self.self_gps = msg

    def _target_gps_cb(self, msg: SensorGps) -> None:
        self.target_gps = msg

    def _claim_done(self, future) -> None:
        try:
            response = future.result()
        except Exception as exc:  # rclpy service exceptions are runtime-specific
            self.get_logger().error(f"申请导引控制权失败：{exc}")
            self.state = GuidanceState.LOCKING
            self.claim_future = None
            return
        self.claim_future = None
        if not response.success:
            self.get_logger().warn(f"导引接管暂未获准：{response.message}")
            self.state = GuidanceState.LOCKING
            return
        self._initialize_png()
        if self.self_position is not None:
            self.path_altitude_down = self.self_position[2]
        self.path_last_update_time = time.monotonic()
        self.state = GuidanceState.ACTIVE
        self.get_logger().warn(
            "视觉目标锁定且控制权交接成功：开始由火箭视觉PNG独占发布"
            "视觉路径 + PX4 TECS设定值"
        )

    def _request_claim(self) -> None:
        if self.claim_future is not None:
            return
        if not self.claim_client.service_is_ready():
            self.get_logger().warn("等待 /rocket_launch/claim_guidance 服务")
            return
        self.state = GuidanceState.CLAIMING
        self.claim_future = self.claim_client.call_async(Trigger.Request())
        self.claim_future.add_done_callback(self._claim_done)

    def _camera_los_ned(self) -> Optional[tuple[float, float]]:
        if self.bbox is None or self.q is None:
            return None
        x, y, width, height = self.bbox
        ex = x + width * 0.5 - self.image_width * 0.5
        ey = y + height * 0.5 - self.image_height * 0.5
        if self.use_velocity_frame_camera_los and self.velocity is not None:
            vx, vy, vz = self.velocity
            horizontal_speed = math.hypot(vx, vy)
            if horizontal_speed > 5.0:
                # PX4's tailsitter attitude uses hover-body axes even in fixed
                # wing flight.  The camera, however, looks along the flight
                # direction.  Use the measured velocity as that forward axis
                # and add the purely visual pixel angles; this avoids a false
                # ~90 degree yaw introduced by rotating through hover axes.
                course = math.atan2(vy, vx)
                path_angle = math.atan2(vz, horizontal_speed)
                return (
                    wrap_pi(course + math.atan2(ex, self.focal)),
                    path_angle
                    + math.atan2(ey, self.focal)
                    + self.camera_boresight_pitch,
                )
        # Optical RDF -> aircraft FRD: (forward,right,down)=(z,x,y).
        north, east, down = rotate_body_to_ned(self.q, (self.focal, ex, ey))
        horizontal = math.hypot(north, east)
        if horizontal < 1e-6:
            return None
        return math.atan2(east, north), math.atan2(down, horizontal)

    def _initialize_png(self) -> None:
        los = self._camera_los_ned()
        if los is None:
            return
        los_az, los_el = los
        vx, vy, vz = self.velocity or (0.0, 0.0, 0.0)
        horizontal_speed = math.hypot(vx, vy)
        if horizontal_speed > 5.0:
            self.command_az = math.atan2(vy, vx)
            self.command_el = math.atan2(vz, horizontal_speed)
        else:
            self.command_az = los_az
            self.command_el = los_el
        self.command_az = clamp_angle_about(
            self.command_az, los_az, self.max_course_offset
        )
        self.command_el = clamp(
            self.command_el, -self.max_path_angle, self.max_path_angle
        )
        self.last_los_az = los_az
        self.last_los_el = los_el
        if self.bbox is not None:
            x, _, width, _ = self.bbox
            ex = x + 0.5 * width - 0.5 * self.image_width
            self.last_image_look_az = math.atan2(ex, self.focal)
            self.fov_edge_fraction = abs(ex) / max(1.0, 0.5 * self.image_width)
        else:
            self.last_image_look_az = None
            self.fov_edge_fraction = 0.0
        self.image_look_az_rate = 0.0
        self.fov_guard_blend = 0.0
        self.fov_guard_rate = 0.0
        self.last_update_time = time.monotonic()

    def _update_png(self, now: float) -> None:
        los = self._camera_los_ned()
        if los is None:
            return
        los_az, los_el = los
        if self.command_az is None or self.last_los_az is None:
            self._initialize_png()
            return

        dt = max(1e-3, now - (self.last_update_time or now))
        delta_az = wrap_pi(los_az - self.last_los_az)
        previous_los_el = self.last_los_el if self.last_los_el is not None else los_el
        delta_el = los_el - previous_los_el
        # PNG remains the nominal guidance law.  The FOV term is a soft bias:
        # it is exactly zero in the central image region and grows smoothly
        # only as the tracked target approaches a horizontal image boundary.
        # Unlike multicopter yaw compensation, this term changes the desired
        # fixed-wing course so PX4 can realize it as a coordinated turn.
        self.fov_guard_rate = 0.0
        self.fov_guard_blend = 0.0
        if self.bbox is not None:
            x, _, width, _ = self.bbox
            ex = x + 0.5 * width - 0.5 * self.image_width
            image_look_az = math.atan2(ex, self.focal)
            self.fov_edge_fraction = abs(ex) / max(1.0, 0.5 * self.image_width)
            if self.last_image_look_az is not None:
                measured_image_rate = (
                    wrap_pi(image_look_az - self.last_image_look_az) / dt
                )
                self.image_look_az_rate = (
                    0.8 * self.image_look_az_rate + 0.2 * measured_image_rate
                )
            self.last_image_look_az = image_look_az

            if self.enable_fov_guard:
                guard_progress = (
                    self.fov_edge_fraction - self.fov_guard_start_fraction
                ) / (
                    self.fov_guard_full_fraction
                    - self.fov_guard_start_fraction
                )
                self.fov_guard_blend = smoothstep01(guard_progress)
                side = 1.0 if image_look_az >= 0.0 else -1.0
                outward_rate = max(0.0, side * self.image_look_az_rate)
                raw_fov_rate = side * self.fov_guard_blend * (
                    self.fov_guard_kp * abs(image_look_az)
                    + self.fov_guard_kd * outward_rate
                )
                self.fov_guard_rate = clamp(
                    raw_fov_rate,
                    -self.fov_guard_rate_limit,
                    self.fov_guard_rate_limit,
                )

        raw_az = wrap_pi(
            self.command_az
            + self.nav_gain * delta_az
            + self.fov_guard_rate * dt
        )
        raw_az = clamp_angle_about(raw_az, los_az, self.max_course_offset)
        az_step = clamp(
            wrap_pi(raw_az - self.command_az),
            -self.max_course_rate * dt,
            self.max_course_rate * dt,
        )
        self.command_az = wrap_pi(self.command_az + az_step)
        raw_el = clamp(
            (self.command_el or 0.0) + self.nav_gain * delta_el,
            -self.max_path_angle,
            self.max_path_angle,
        )
        el_step = clamp(
            raw_el - (self.command_el or 0.0),
            -self.max_path_rate * dt,
            self.max_path_rate * dt,
        )
        self.command_el = clamp(
            (self.command_el or 0.0) + el_step,
            -self.max_path_angle,
            self.max_path_angle,
        )
        self.last_los_az = los_az
        self.last_los_el = los_el
        self.last_update_time = now

    def _publish_guidance(self) -> None:
        if self.command_az is None or self.command_el is None:
            return
        # Use apparent target size for a small terminal speed reduction.  Truth
        # range is evaluation-only and never enters this command.
        if self.bbox is not None:
            _, _, width, height = self.bbox
            apparent_size = float(max(width, height))
            span = max(1.0, self.slowdown_bbox_full - self.slowdown_bbox_start)
            slowdown = clamp(
                (apparent_size - self.slowdown_bbox_start) / span, 0.0, 1.0
            )
            self.speed_command = (
                self.cruise_speed
                + slowdown * (self.terminal_speed - self.cruise_speed)
            )
        speed = clamp(self.speed_command, self.min_speed, self.max_speed)
        self._publish_tecs_path(speed)

    def _publish_tecs_path(self, speed: float) -> None:
        """Realize visual PNG as a moving path while PX4 TECS protects energy.

        The moving point is not an intercept point.  Its azimuth/elevation are
        updated continuously from camera LOS, while PX4 converts that path into
        bank, pitch and throttle and coordinates airspeed with altitude.
        """
        if self.self_position is None or self.command_az is None:
            return

        now = time.monotonic()
        dt = clamp(now - (self.path_last_update_time or now), 0.0, 0.2)
        self.path_last_update_time = now
        if self.path_altitude_down is None:
            self.path_altitude_down = self.self_position[2]

        detection_fresh = (
            self.bbox is not None
            and now - self.last_detection_time <= self.detection_timeout
        )
        if detection_fresh and self.command_el is not None:
            down_rate = clamp(
                speed * math.sin(self.command_el),
                -self.path_max_altitude_rate,
                self.path_max_altitude_rate,
            )
            self.path_altitude_down += down_rate * dt

        # NED z is down: -max_altitude is the upper bound in the sky and
        # -min_altitude is the hard floor that prevents terminal ground impact.
        self.path_altitude_down = clamp(
            self.path_altitude_down,
            -self.path_max_altitude,
            -self.path_min_altitude,
        )
        north, east, _ = self.self_position
        target_north = north + self.path_lookahead * math.cos(self.command_az)
        target_east = east + self.path_lookahead * math.sin(self.command_az)
        velocity_north = speed * math.cos(self.command_az)
        velocity_east = speed * math.sin(self.command_az)

        mode = OffboardControlMode()
        mode.timestamp = self._timestamp_us()
        mode.position = True
        self.offboard_pub.publish(mode)

        nan = float("nan")
        setpoint = TrajectorySetpoint()
        setpoint.timestamp = self._timestamp_us()
        setpoint.position = [
            float(target_north),
            float(target_east),
            float(self.path_altitude_down),
        ]
        # PX4 v1.16 uses this vector as path tangent.  TECS owns the actual
        # airspeed setpoint, configured at 18 m/s by the launch script.
        setpoint.velocity = [
            float(velocity_north),
            float(velocity_east),
            0.0,
        ]
        # The final validated controller intentionally leaves acceleration
        # unset: PNG + soft FOV protection define the path, while PX4
        # NPFG/TECS realizes that path and protects airspeed and altitude.
        setpoint.acceleration = [nan, nan, nan]
        setpoint.yaw = float(self.command_az)
        setpoint.yawspeed = nan
        self.trajectory_pub.publish(setpoint)

    def _distance_to_target(self) -> Optional[float]:
        if self.self_position is not None and self.target_position is not None:
            return math.sqrt(
                sum(
                    (target - own) ** 2
                    for target, own in zip(self.target_position, self.self_position)
                )
            )
        if self.self_gps is None or self.target_gps is None:
            return None
        earth_radius = 6378137.0
        lat1 = math.radians(self.self_gps.latitude_deg)
        lat2 = math.radians(self.target_gps.latitude_deg)
        d_north = (lat2 - lat1) * earth_radius
        d_east = (
            math.radians(self.target_gps.longitude_deg - self.self_gps.longitude_deg)
            * earth_radius
            * math.cos(0.5 * (lat1 + lat2))
        )
        d_up = self.target_gps.altitude_msl_m - self.self_gps.altitude_msl_m
        return math.sqrt(d_north * d_north + d_east * d_east + d_up * d_up)

    def _tick(self) -> None:
        now = time.monotonic()
        detection_fresh = (
            self.bbox is not None and now - self.last_detection_time <= self.detection_timeout
        )

        if self.state is GuidanceState.LOCKING:
            if not self.launch_ready:
                self.state = GuidanceState.WAIT_LAUNCH
                return
            if (
                detection_fresh
                and self.valid_streak >= self.confirm_frames
                and self.q is not None
                and self.position_valid
            ):
                self.get_logger().warn(
                    f"YOLO连续确认 {self.valid_streak} 帧，申请视觉PNG控制权"
                )
                self._request_claim()
            return

        if self.state is not GuidanceState.ACTIVE:
            return

        if detection_fresh and not self._terminal_coast:
            if self._lost_logged:
                self.get_logger().warn("目标重新进入有效检测，重新初始化PNG角度")
                self._initialize_png()
                self._lost_logged = False
            self._update_png(now)
        elif now - self.last_detection_time > self.lost_continue:
            if not self._lost_logged:
                if self.allow_reacquisition:
                    self.get_logger().error(
                        "目标检测超时：固定翼不能悬停，保持最后安全航向继续前飞"
                    )
                else:
                    self._terminal_coast = True
                    self.bbox = None
                    self.get_logger().error(
                        "目标检测超时：进入末段直飞，不再接受越过目标后的重捕获"
                    )
                self._lost_logged = True

        self._publish_guidance()

        distance = self._distance_to_target()
        if distance is not None:
            self.min_distance = min(self.min_distance, distance)
            if distance <= self.hit_radius and not self.hit_reported:
                self.hit_reported = True
                self.get_logger().warn(
                    f"拦截流程成功：真值距离 {distance:.2f} m <= {self.hit_radius:.1f} m；继续直飞"
                )

        if now - self._last_log >= 1.0:
            self._last_log = now
            bbox_text = "NONE" if self.bbox is None else str(self.bbox)
            dist_text = "NA" if distance is None else f"{distance:.1f}m"
            altitude = (
                -self.path_altitude_down
                if self.path_altitude_down is not None
                else math.nan
            )
            control_text = (
                f"path_sp=(course={math.degrees(self.command_az or 0.0):.1f}deg,"
                f"alt={altitude:.1f}m,TECS=18m/s)"
            )
            self.get_logger().info(
                f"[ACTIVE] bbox={bbox_text} {control_text} "
                f"fov=(edge={self.fov_edge_fraction:.2f},"
                f"blend={self.fov_guard_blend:.2f},"
                f"bias={math.degrees(self.fov_guard_rate):.1f}deg/s) "
                f"speed_sp={self.speed_command:.1f}m/s "
                f"dist={dist_text} min={self.min_distance:.1f}m"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RocketVisionPNG()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
