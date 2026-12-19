#!/usr/bin/env python3

"""Coordinate a simulation rail release with a PX4 tailsitter transition.

This node intentionally stops at a straight capture flight.  It provides a
clean hand-off point for proportional-navigation or vision guidance later,
without coupling either algorithm to the launch mechanism.
"""

from __future__ import annotations

import math
import threading
import time
from enum import Enum, auto
from typing import Optional

import rclpy
from gz.msgs10.vector3d_pb2 import Vector3d
from gz.transport13 import Node as GzNode
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
)
from px4_msgs.msg import VehicleLocalPosition, VtolVehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


class LaunchState(Enum):
    READY = auto()
    ALIGNING = auto()
    ARMING = auto()
    LAUNCHING = auto()
    CAPTURE = auto()
    GUIDANCE_READY = auto()
    GUIDANCE_ACTIVE = auto()
    FAILED = auto()


class RocketLaunchManager(Node):
    """Release, accelerate, transition, and establish straight flight."""

    def __init__(self) -> None:
        super().__init__("rocket_launch_manager")

        self.world_name = self._param("world_name", "default")
        self.aircraft_model = self._param(
            "aircraft_model", "rocket_quadtailsitter_b_0"
        )
        self.launch_topic = self._param(
            "launch_topic", "/rocket_launcher/launch"
        )
        self.heading_deg = float(self._param("launch_heading_deg", 90.0))
        self.elevation_deg = float(self._param("launch_elevation_deg", 25.0))
        self.launch_speed = float(self._param("launch_speed_mps", 20.0))
        self.arm_settle = float(self._param("arm_settle_s", 1.0))
        self.heading_align = float(self._param("heading_align_s", 4.0))
        self.align_heading_on_trigger = bool(
            self._param("align_heading_on_trigger", True)
        )
        self.force_arm_in_sim = bool(self._param("force_arm_in_sim", True))
        # CAPTURE uses a moving look-ahead point so the path controller holds
        # the requested cruise without aiming at a distant stationary point.
        self.capture_distance = float(self._param("capture_distance_m", 55.0))
        self.capture_altitude_gain = float(
            self._param("capture_altitude_gain_m", 10.0)
        )
        self.capture_target_speed = float(
            self._param("capture_target_speed_mps", 20.0)
        )
        self.capture_min_speed = float(
            self._param("capture_min_speed_mps", 18.0)
        )
        self.capture_max_speed = float(
            self._param("capture_max_speed_mps", 22.0)
        )
        self.capture_stable_s = float(
            self._param("capture_stable_s", 4.0)
        )
        self.capture_max_vertical_speed = float(
            self._param("capture_max_vertical_speed_mps", 2.5)
        )
        self.capture_max_course_error = math.radians(
            float(self._param("capture_max_course_error_deg", 15.0))
        )
        self.capture_max_cross_track = float(
            self._param("capture_max_cross_track_m", 15.0)
        )
        self.capture_max_altitude_error = float(
            self._param("capture_max_altitude_error_m", 4.0)
        )
        self.guidance_ready_distance = float(
            self._param("guidance_ready_distance_m", 35.0)
        )
        self.transition_timeout = float(self._param("transition_timeout_s", 8.0))
        self.command_retry = float(self._param("command_retry_s", 2.5))
        self.command_period = float(self._param("command_period_s", 0.25))
        self.rate_hz = float(self._param("setpoint_rate_hz", 20.0))
        self.topic_prefix = str(self._param("px4_topic_prefix", "/fmu")).rstrip("/")
        self.vtol_status_topic = str(
            self._param(
                "vtol_status_topic",
                f"{self.topic_prefix}/out/vtol_vehicle_status",
            )
        )
        self.target_system = int(self._param("target_system", 1))
        self.auto_trigger_delay = float(self._param("auto_trigger_delay_s", -1.0))
        self.require_target_ready = bool(self._param("require_target_ready", False))
        self.target_ready_topic = str(
            self._param("target_ready_topic", "/target_sim/ready")
        )
        self.auto_target_intercept_trigger = bool(
            self._param("auto_target_intercept_trigger", False)
        )
        self.target_position_topic = str(
            self._param(
                "target_position_topic",
                "/px4_2/fmu/out/vehicle_local_position",
            )
        )
        self.target_min_cruise_speed = float(
            self._param("target_min_cruise_speed_mps", 14.0)
        )
        self.target_speed_stable_s = float(
            self._param("target_speed_stable_s", 0.7)
        )
        self.target_origin_north = float(self._param("target_origin_north_m", 0.0))
        self.target_origin_east = float(self._param("target_origin_east_m", 40.0))
        self.target_origin_down = float(self._param("target_origin_down_m", 0.0))
        self.predicted_ready_time = float(
            self._param("predicted_guidance_ready_s", 8.0)
        )
        self.predicted_ready_forward = float(
            self._param("predicted_rocket_ready_forward_m", 60.0)
        )
        self.predicted_ready_altitude = float(
            self._param("predicted_rocket_ready_altitude_m", 6.0)
        )
        self.acquisition_min_range = float(
            self._param("acquisition_min_range_m", 70.0)
        )
        self.acquisition_max_range = float(
            self._param("acquisition_max_range_m", 150.0)
        )
        self.acquisition_max_az_error = math.radians(
            float(self._param("acquisition_max_az_error_deg", 15.0))
        )
        self.acquisition_max_el_error = math.radians(
            float(self._param("acquisition_max_el_error_deg", 12.0))
        )
        self.guidance_ready_topic = str(
            self._param("guidance_ready_topic", "/rocket_launch/guidance_ready")
        )
        self.guidance_claim_service = str(
            self._param("guidance_claim_service", "/rocket_launch/claim_guidance")
        )

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        signal_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            f"{self.topic_prefix}/in/offboard_control_mode",
            qos,
        )
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint,
            f"{self.topic_prefix}/in/trajectory_setpoint",
            qos,
        )
        self.command_pub = self.create_publisher(
            VehicleCommand, f"{self.topic_prefix}/in/vehicle_command", qos
        )
        self.vtol_status_sub = self.create_subscription(
            VtolVehicleStatus,
            self.vtol_status_topic,
            self._vtol_status_callback,
            qos,
        )
        self.position_sub = self.create_subscription(
            VehicleLocalPosition,
            f"{self.topic_prefix}/out/vehicle_local_position",
            self._position_callback,
            qos,
        )
        self.target_ready_sub = self.create_subscription(
            Bool, self.target_ready_topic, self._target_ready_callback, signal_qos
        )
        self.target_position_sub = self.create_subscription(
            VehicleLocalPosition,
            self.target_position_topic,
            self._target_position_callback,
            qos,
        )
        self.guidance_ready_pub = self.create_publisher(
            Bool, self.guidance_ready_topic, signal_qos
        )
        self.trigger_service = self.create_service(
            Trigger, "/rocket_launch/trigger", self._trigger_callback
        )
        self.guidance_claim_srv = self.create_service(
            Trigger, self.guidance_claim_service, self._claim_guidance_callback
        )
        # Keep a native Gazebo Transport publisher alive from startup.  A
        # one-shot `gz topic` subprocess spends roughly 0.8 s in discovery;
        # during that delay PX4's fixed-wing controller would wind up while
        # the aircraft was still clamped to the rail.
        self.gz_node = GzNode()
        self.gz_launch_pub = self.gz_node.advertise(
            self.launch_topic, Vector3d
        )

        self.state = LaunchState.READY
        self.vtol_status: Optional[VtolVehicleStatus] = None
        self.position: Optional[VehicleLocalPosition] = None
        self.target_ready = False
        self.target_position: Optional[VehicleLocalPosition] = None
        self.target_speed_stable_since: Optional[float] = None
        self.target_cruise_confirmed = False
        self.origin_n = 0.0
        self.origin_e = 0.0
        self.origin_d = 0.0
        self.launch_time: Optional[float] = None
        self.capture_stable_since: Optional[float] = None
        self.capture_last_unstable_reason = "尚未进入固定翼捕获"
        self.trigger_time: Optional[float] = None
        self.align_time: Optional[float] = None
        self.node_start_time = time.monotonic()
        self.released = False
        self.release_error: Optional[str] = None
        self._lock = threading.Lock()
        self._last_log_time = 0.0
        self._last_command_time = 0.0
        self._last_scheduler_log_time = 0.0

        self.timer = self.create_timer(1.0 / max(self.rate_hz, 2.0), self._tick)
        self.get_logger().info(
            "小火箭发射管理器就绪：等待PX4位置/状态；"
            "触发服务 /rocket_launch/trigger"
        )
        self.get_logger().info(
            f"发射设定：航向 {self.heading_deg:.1f} deg，仰角 "
            f"{self.elevation_deg:.1f} deg，速度 {self.launch_speed:.1f} m/s"
        )
        if self.auto_target_intercept_trigger:
            self.get_logger().info(
                "两阶段自动发射已启用：先确认目标巡航速度，再按预计视觉捕获窗口触发；"
                f"目标速度阈值={self.target_min_cruise_speed:.1f}m/s，"
                f"预计GUIDANCE_READY={self.predicted_ready_time:.1f}s，"
                f"捕获距离={self.acquisition_min_range:.0f}-"
                f"{self.acquisition_max_range:.0f}m"
            )

    def _param(self, name: str, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _timestamp_us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    def _vtol_status_callback(self, msg: VtolVehicleStatus) -> None:
        self.vtol_status = msg

    def _position_callback(self, msg: VehicleLocalPosition) -> None:
        self.position = msg

    def _target_ready_callback(self, msg: Bool) -> None:
        self.target_ready = bool(msg.data)

    def _target_position_callback(self, msg: VehicleLocalPosition) -> None:
        self.target_position = msg

    def _auto_target_acquisition_tick(self) -> None:
        """Use truth only to choose a launch window for later visual acquisition.

        Stage 1 confirms measured target cruise speed. Stage 2 predicts where
        target and rocket will be when the rocket becomes guidance-ready, then
        fires only when target range and camera-relative LOS fall in the
        acquisition gate. No precomputed intercept point is passed to guidance.
        """
        ready, reason = self._ready()
        target = self.target_position
        now = time.monotonic()

        if not ready or target is None:
            if now - self._last_scheduler_log_time >= 1.0:
                self._last_scheduler_log_time = now
                detail = reason if not ready else "尚未收到目标机位置/速度"
                self.get_logger().info(f"[AUTO_STAGE_1] {detail}")
            return
        if not (target.xy_valid and target.v_xy_valid):
            if now - self._last_scheduler_log_time >= 1.0:
                self._last_scheduler_log_time = now
                self.get_logger().info("[AUTO_STAGE_1] 目标机本地位置或速度尚未有效")
            return

        path_speed = math.hypot(float(target.vx), float(target.vy))

        if path_speed < self.target_min_cruise_speed:
            self.target_speed_stable_since = None
            if now - self._last_scheduler_log_time >= 1.0:
                self._last_scheduler_log_time = now
                self.get_logger().info(
                    f"[AUTO_STAGE_1] 等待目标稳定巡航："
                    f"v=({target.vx:.1f},{target.vy:.1f})m/s，要求|v|>="
                    f"{self.target_min_cruise_speed:.1f}m/s"
                )
            return

        if self.target_speed_stable_since is None:
            self.target_speed_stable_since = now
        stable_elapsed = now - self.target_speed_stable_since
        if stable_elapsed < self.target_speed_stable_s:
            if now - self._last_scheduler_log_time >= 1.0:
                self._last_scheduler_log_time = now
                self.get_logger().info(
                    f"[AUTO_STAGE_1] 巡航速度稳定计时 {stable_elapsed:.1f}/"
                    f"{self.target_speed_stable_s:.1f}s，|v|={path_speed:.1f}m/s"
                )
            return

        if not self.target_cruise_confirmed:
            self.target_cruise_confirmed = True
            self.get_logger().warn(
                f"AUTO_STAGE_1完成：目标实测巡航速度 {path_speed:.1f}m/s 已稳定，"
                "进入预计相机捕获窗口调度"
            )

        prediction_time = self.predicted_ready_time
        target_n = (
            self.target_origin_north + float(target.x)
            + float(target.vx) * prediction_time
        )
        target_e = (
            self.target_origin_east + float(target.y)
            + float(target.vy) * prediction_time
        )
        target_d = (
            self.target_origin_down + float(target.z)
            + float(target.vz) * prediction_time
        )

        assert self.position is not None
        heading = math.radians(self.heading_deg)
        rocket_n = (
            float(self.position.x)
            + self.predicted_ready_forward * math.cos(heading)
        )
        rocket_e = (
            float(self.position.y)
            + self.predicted_ready_forward * math.sin(heading)
        )
        rocket_d = float(self.position.z) - self.predicted_ready_altitude

        dn = target_n - rocket_n
        de = target_e - rocket_e
        dd = target_d - rocket_d
        horizontal_range = math.hypot(dn, de)
        predicted_range = math.sqrt(horizontal_range * horizontal_range + dd * dd)
        los_az = math.atan2(de, dn)
        az_error = math.atan2(
            math.sin(los_az - heading), math.cos(los_az - heading)
        )
        el_error = math.atan2(-dd, max(horizontal_range, 1e-6))

        in_range = (
            self.acquisition_min_range
            <= predicted_range
            <= self.acquisition_max_range
        )
        in_view = (
            abs(az_error) <= self.acquisition_max_az_error
            and abs(el_error) <= self.acquisition_max_el_error
        )

        if now - self._last_scheduler_log_time >= 1.0:
            self._last_scheduler_log_time = now
            self.get_logger().info(
                f"[AUTO_STAGE_2] 预计捕获：range={predicted_range:.1f}m "
                f"az_err={math.degrees(az_error):+.1f}deg "
                f"el={math.degrees(el_error):+.1f}deg；"
                f"窗口={self.acquisition_min_range:.0f}-"
                f"{self.acquisition_max_range:.0f}m/±"
                f"{math.degrees(self.acquisition_max_az_error):.0f}deg"
            )

        if not (in_range and in_view):
            return

        self.get_logger().warn(
            f"AUTO_STAGE_2完成：预计GUIDANCE_READY时目标距离"
            f"{predicted_range:.1f}m、方位误差"
            f"{math.degrees(az_error):+.1f}deg，进入相机捕获窗口并自动发射"
        )
        response = Trigger.Response()
        self._trigger_callback(Trigger.Request(), response)
        if not response.success:
            self.get_logger().error(f"自动触发失败：{response.message}")

    def _ready(self) -> tuple[bool, str]:
        if self.vtol_status is None:
            return False, "尚未收到PX4 vtol_vehicle_status（检查MicroXRCEAgent）"
        if self.position is None:
            return False, "尚未收到PX4 vehicle_local_position"
        if not (self.position.xy_valid and self.position.z_valid):
            return False, "PX4本地位置尚未有效"
        if self.require_target_ready and not self.target_ready:
            return False, "目标无人机尚未起飞并稳定悬停"
        return True, "ready"

    def _claim_guidance_callback(
        self, _request: Trigger.Request, response: Trigger.Response
    ):
        """Atomically stop launch setpoints and grant control to guidance."""
        with self._lock:
            if self.state is LaunchState.GUIDANCE_ACTIVE:
                response.success = True
                response.message = "导引控制权已经交接"
                return response
            if self.state is not LaunchState.GUIDANCE_READY:
                response.success = False
                response.message = f"尚不能交接：当前状态 {self.state.name}"
                return response
            self.state = LaunchState.GUIDANCE_ACTIVE

        response.success = True
        response.message = "导引控制权已交接；发射管理器停止发布Offboard设定值"
        self.get_logger().warn(
            "GUIDANCE_ACTIVE：控制权已交给视觉比例导引，发射管理器停止发布设定值"
        )
        return response

    def _trigger_callback(self, _request: Trigger.Request, response: Trigger.Response):
        with self._lock:
            if self.state is not LaunchState.READY:
                response.success = False
                response.message = f"不能重复发射：当前状态 {self.state.name}"
                return response

            ready, reason = self._ready()
            if not ready:
                response.success = False
                response.message = reason
                return response

            assert self.position is not None
            self.origin_n = float(self.position.x)
            self.origin_e = float(self.position.y)
            self.origin_d = float(self.position.z)
            now = time.monotonic()
            if self.align_heading_on_trigger:
                self.align_time = now
                self.state = LaunchState.ALIGNING
            else:
                self.trigger_time = now
                self.state = LaunchState.ARMING

        if self.align_heading_on_trigger:
            # An inclined tailsitter can have an ambiguous magnetic heading
            # while stationary.  The launcher azimuth is known, so use PX4's
            # fixed-yaw magnetometer calibration before forced arming.
            self._publish_heading_alignment()
            response.message = "发射已触发：先按发射架方位对准航向，再解锁和释放"
            self.get_logger().warn(
                f"ALIGNING：按发射架已知航向 {self.heading_deg:.1f} deg 对准磁航向"
            )
        else:
            self._publish_arm_offboard()
            response.message = "发射已触发：先解锁，随后转换并以20 m/s释放"
            self.get_logger().warn("ARMING：已收到触发命令，保持多旋翼状态解锁")
        response.success = True
        return response

    def _release_worker(self) -> None:
        heading = math.radians(self.heading_deg)
        elevation = math.radians(self.elevation_deg)
        horizontal_speed = self.launch_speed * math.cos(elevation)
        east_speed = horizontal_speed * math.sin(heading)
        north_speed = horizontal_speed * math.cos(heading)
        up_speed = self.launch_speed * math.sin(elevation)

        try:
            if not self.gz_launch_pub.valid():
                raise RuntimeError("Gazebo发射发布器无效")
            if not self.gz_launch_pub.has_connections():
                raise RuntimeError("Gazebo发射插件尚未连接")

            velocity = Vector3d()
            velocity.x = east_speed
            velocity.y = north_speed
            velocity.z = up_speed
            if not self.gz_launch_pub.publish(velocity):
                raise RuntimeError("Gazebo Transport发布失败")

            with self._lock:
                self.released = True
            self.get_logger().warn(
                f"SEPARATED：已请求精确初速度 ENU=({east_speed:.2f}, "
                f"{north_speed:.2f}, {up_speed:.2f}) m/s"
            )
        except RuntimeError as exc:
            with self._lock:
                self.release_error = str(exc)
                self.state = LaunchState.FAILED
            self.get_logger().error(f"Gazebo释放失败：{exc}")

    def _tick(self) -> None:
        ready_msg = Bool()
        ready_msg.data = self.state is LaunchState.GUIDANCE_READY
        self.guidance_ready_pub.publish(ready_msg)

        # Always pre-stream a valid Offboard heartbeat and launch-direction
        # velocity.  This satisfies PX4's >2 Hz prerequisite before trigger,
        # but does not change flight mode or arm the vehicle by itself.
        if self.state is LaunchState.READY:
            self._publish_launch_velocity()
            if self.auto_target_intercept_trigger:
                self._auto_target_acquisition_tick()
            elif self.auto_trigger_delay >= 0.0:
                ready, _ = self._ready()
                if ready and time.monotonic() - self.node_start_time >= self.auto_trigger_delay:
                    dummy_request = Trigger.Request()
                    dummy_response = Trigger.Response()
                    self._trigger_callback(dummy_request, dummy_response)
            self._periodic_status_log()
            return

        if self.state is LaunchState.FAILED:
            self._periodic_status_log()
            return

        if self.state is LaunchState.GUIDANCE_ACTIVE:
            # The claim service is the ownership boundary.  Publishing even a
            # harmless-looking setpoint here would reintroduce two writers on
            # PX4's trajectory_setpoint input.
            self._periodic_status_log()
            return

        now = time.monotonic()
        if self.state is LaunchState.ALIGNING:
            self._publish_launch_velocity()
            if now - (self.align_time or now) >= self.heading_align:
                self.trigger_time = now
                self.state = LaunchState.ARMING
                self._publish_arm_offboard()
                self.get_logger().warn(
                    "ARMING：航向对准等待完成，保持多旋翼状态解锁"
                )
            self._periodic_status_log()
            return

        if self.state is LaunchState.ARMING:
            self._publish_launch_velocity()
            arm_elapsed = now - (self.trigger_time or now)
            if now - self._last_command_time >= self.command_period:
                self._publish_arm_offboard()
            if arm_elapsed >= self.arm_settle:
                self.launch_time = now
                self.state = LaunchState.LAUNCHING
                self._publish_transition()
                threading.Thread(target=self._release_worker, daemon=True).start()
                self.get_logger().warn(
                    "LAUNCH：解锁等待完成，开始前转换并通知Gazebo释放"
                )
            self._periodic_status_log()
            return

        elapsed = now - (self.launch_time or now)
        fixed_wing = bool(
            self.vtol_status is not None
            and self.vtol_status.vehicle_vtol_state
            == VtolVehicleStatus.VEHICLE_VTOL_STATE_FW
        )

        if self.state is LaunchState.LAUNCHING:
            self._publish_launch_velocity()
            if (elapsed <= self.command_retry
                    and now - self._last_command_time >= self.command_period):
                self._publish_transition()

            if self.released and fixed_wing:
                self.state = LaunchState.CAPTURE
                self.capture_stable_since = None
                self.get_logger().warn(
                    "CAPTURE：PX4已进入固定翼状态，"
                    "由位置路径和TECS协调空速与高度；"
                    f"要求连续稳定 {self.capture_stable_s:.1f}s 后才允许比例导引接管"
                )
            elif elapsed > self.transition_timeout:
                # Keep controlling the vehicle instead of dropping Offboard.
                self.state = LaunchState.CAPTURE
                self.capture_stable_since = None
                self.get_logger().error(
                    "转换状态等待超时；仍进入直线捕获，请检查PX4终端和飞行姿态"
                )

        if self.state in (LaunchState.CAPTURE, LaunchState.GUIDANCE_READY):
            self._publish_capture_path()
            if self.state is LaunchState.CAPTURE:
                stable, reason = self._capture_is_stable()
                if stable:
                    if self.capture_stable_since is None:
                        self.capture_stable_since = now
                        self.get_logger().info(
                            "CAPTURE_STABLE：速度、航向、高度变化均进入门限，"
                            f"开始连续 {self.capture_stable_s:.1f}s 计时"
                        )
                    stable_elapsed = now - self.capture_stable_since
                    if stable_elapsed >= self.capture_stable_s:
                        self.state = LaunchState.GUIDANCE_READY
                        self.get_logger().warn(
                            "GUIDANCE_READY：固定翼已连续稳定直飞 "
                            f"{stable_elapsed:.1f}s，可由视觉比例导引接管"
                        )
                else:
                    self.capture_stable_since = None
                    self.capture_last_unstable_reason = reason

        self._periodic_status_log()

    def _course_components(self, magnitude: float) -> tuple[float, float]:
        heading = math.radians(self.heading_deg)
        return magnitude * math.cos(heading), magnitude * math.sin(heading)

    def _publish_launch_velocity(self) -> None:
        elevation = math.radians(self.elevation_deg)
        horizontal = self.launch_speed * math.cos(elevation)
        north, east = self._course_components(horizontal)
        down = -self.launch_speed * math.sin(elevation)

        mode = OffboardControlMode()
        mode.timestamp = self._timestamp_us()
        mode.position = False
        mode.velocity = True
        self.offboard_pub.publish(mode)

        setpoint = TrajectorySetpoint()
        nan = float("nan")
        setpoint.timestamp = self._timestamp_us()
        setpoint.position = [nan, nan, nan]
        setpoint.velocity = [float(north), float(east), float(down)]
        setpoint.acceleration = [nan, nan, nan]
        setpoint.yaw = math.radians(self.heading_deg)
        setpoint.yawspeed = nan
        self.trajectory_pub.publish(setpoint)

    def _publish_capture_path(self) -> None:
        """Use PX4's proven fixed-wing position/TECS loop during transition."""
        heading = math.radians(self.heading_deg)
        heading_n = math.cos(heading)
        heading_e = math.sin(heading)
        if self.position is None:
            along_track = 0.0
        else:
            dn = float(self.position.x) - self.origin_n
            de = float(self.position.y) - self.origin_e
            along_track = max(0.0, dn * heading_n + de * heading_e)
        target_along = along_track + self.capture_distance
        velocity_n, velocity_e = self._course_components(self.capture_target_speed)

        mode = OffboardControlMode()
        mode.timestamp = self._timestamp_us()
        mode.position = True
        self.offboard_pub.publish(mode)

        setpoint = TrajectorySetpoint()
        nan = float("nan")
        setpoint.timestamp = self._timestamp_us()
        setpoint.position = [
            self.origin_n + target_along * heading_n,
            self.origin_e + target_along * heading_e,
            self.origin_d - self.capture_altitude_gain,
        ]
        setpoint.velocity = [float(velocity_n), float(velocity_e), 0.0]
        setpoint.acceleration = [nan, nan, nan]
        setpoint.yaw = heading
        setpoint.yawspeed = nan
        self.trajectory_pub.publish(setpoint)

    def _capture_is_stable(self) -> tuple[bool, str]:
        """Require genuine straight cruise before exposing guidance control."""
        if self.position is None:
            return False, "没有本地位置"
        if not (self.position.xy_valid and self.position.z_valid
                and self.position.v_xy_valid and self.position.v_z_valid):
            return False, "位置或速度无效"

        dn = float(self.position.x) - self.origin_n
        de = float(self.position.y) - self.origin_e
        speed = math.hypot(float(self.position.vx), float(self.position.vy))
        distance = math.sqrt(dn * dn + de * de
                             + (float(self.position.z) - self.origin_d) ** 2)
        if distance < self.guidance_ready_distance:
            return False, (
                f"离架距离 {distance:.1f}m < {self.guidance_ready_distance:.1f}m"
            )
        if speed < self.capture_min_speed:
            return False, f"水平速度 {speed:.1f}m/s 过低"
        if speed > self.capture_max_speed:
            return False, f"水平速度 {speed:.1f}m/s 过高"
        if abs(float(self.position.vz)) > self.capture_max_vertical_speed:
            return False, f"垂向速度 {self.position.vz:+.1f}m/s 过大"
        target_down = self.origin_d - self.capture_altitude_gain
        altitude_error = float(self.position.z) - target_down
        if abs(altitude_error) > self.capture_max_altitude_error:
            return False, f"高度误差 {altitude_error:+.1f}m 过大"

        heading = math.radians(self.heading_deg)
        course = math.atan2(float(self.position.vy), float(self.position.vx))
        course_error = math.atan2(
            math.sin(course - heading), math.cos(course - heading)
        )
        if abs(course_error) > self.capture_max_course_error:
            return False, (
                f"航迹误差 {math.degrees(course_error):+.1f}deg 过大"
            )

        cross_track = -dn * math.sin(heading) + de * math.cos(heading)
        if abs(cross_track) > self.capture_max_cross_track:
            return False, f"横向偏差 {cross_track:+.1f}m 过大"
        return True, "stable"

    def _publish_arm_offboard(self) -> None:
        self._vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0
        )
        force_code = 21196.0 if self.force_arm_in_sim else 0.0
        self._vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0,
            param2=force_code,
            from_external=not self.force_arm_in_sim,
        )
        self._last_command_time = time.monotonic()

    def _publish_heading_alignment(self) -> None:
        self._vehicle_command(
            VehicleCommand.VEHICLE_CMD_FIXED_MAG_CAL_YAW,
            param1=self.heading_deg,
            param2=0.0,
        )

    def _publish_transition(self) -> None:
        # MAV_VTOL_STATE_FW = 4.  param2=0 requests the normal transition.
        self._vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION,
            param1=4.0,
            param2=0.0,
        )
        self._last_command_time = time.monotonic()

    def _vehicle_command(
        self,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
        from_external: bool = True,
    ) -> None:
        msg = VehicleCommand()
        msg.timestamp = self._timestamp_us()
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.command = int(command)
        msg.target_system = self.target_system
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = from_external
        self.command_pub.publish(msg)

    def _distance_from_origin(self) -> float:
        if self.position is None:
            return 0.0
        dn = float(self.position.x) - self.origin_n
        de = float(self.position.y) - self.origin_e
        dd = float(self.position.z) - self.origin_d
        return math.sqrt(dn * dn + de * de + dd * dd)

    def _periodic_status_log(self) -> None:
        now = time.monotonic()
        if now - self._last_log_time < 1.0:
            return
        self._last_log_time = now
        if self.position is None or self.vtol_status is None:
            self.get_logger().info(
                f"[{self.state.name}] 等待PX4 DDS数据... vtol="
                f"{'YES' if self.vtol_status else 'NO'} "
                f"pos={'YES' if self.position else 'NO'}"
            )
            return
        stable_text = ""
        if self.state is LaunchState.CAPTURE:
            if self.capture_stable_since is None:
                stable_text = f" stable=RESET({self.capture_last_unstable_reason})"
            else:
                stable_text = (
                    f" stable={now - self.capture_stable_since:.1f}/"
                    f"{self.capture_stable_s:.1f}s"
                )
        self.get_logger().info(
            f"[{self.state.name}] vtol_state={self.vtol_status.vehicle_vtol_state} "
            f"NED=({self.position.x:.1f},{self.position.y:.1f},{self.position.z:.1f}) "
            f"V=({self.position.vx:.1f},{self.position.vy:.1f},{self.position.vz:.1f})"
            f"{stable_text}"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RocketLaunchManager()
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
