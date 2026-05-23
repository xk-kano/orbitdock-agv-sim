import math
from dataclasses import dataclass

import rclpy
from action_msgs.msg import GoalStatus
from gazebo_msgs.msg import LinkStates, ModelStates
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Float64


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


class OrbitMissionController(Node):
    def __init__(self):
        super().__init__("orbit_mission_controller")
        self.declare_parameters(
            "",
            [
                ("target_name", "rotating_target"),
                ("target_angular_velocity", 0.30),
                ("use_configured_target_omega_prior", True),
                ("target_angular_velocity_reference_scale", 1.0),
                ("target_angular_velocity_reference_bias", 0.0),
                ("use_perceived_target_omega", True),
                ("target_angular_velocity_topic", "/target/angular_velocity"),
                ("perceived_omega_timeout", 3.0),
                ("use_perceived_target_phase", True),
                ("use_perceived_phase_as_orbit_clock", False),
                ("target_phase_topic", "/target/docking_ring_phase"),
                ("perceived_phase_timeout", 3.0),
                ("phase_min_confidence_for_control", 0.55),
                ("phase_filter_alpha", 0.45),
                ("max_phase_innovation", 0.55),
                ("visual_min_confidence_for_control", 0.45),
                ("visual_error_filter_alpha", 0.35),
                ("max_visual_bearing_error", 0.85),
                ("max_perceived_omega", 2.5),
                ("omega_initial_filter_alpha", 0.35),
                ("omega_follow_filter_alpha", 0.06),
                ("omega_fit_min_confidence", 0.60),
                ("omega_fit_min_samples", 2),
                ("omega_fit_min_duration", 4.0),
                ("omega_fit_max_residual", 0.28),
                ("omega_fit_max_prior_deviation", 0.12),
                ("omega_measurement_max_deviation", 0.55),
                ("reject_opposite_direction_omega", True),
                ("use_raw_phase_for_omega_fit", True),
                ("phase_correction_gain", 0.25),
                ("use_docking_ring_normal_lock", True),
                ("use_fixed_reconstruction_staging", True),
                ("reconstruction_staging_phase", 3.14159265359),
                ("orbit_radius", 1.25),
                ("relative_angle", 0.0),
                ("orbit_duration", 60.0),
                ("startup_delay", 4.0),
                ("control_rate", 20.0),
                ("model_states_topic", "/gazebo/model_states"),
                ("link_states_topic", "/gazebo/link_states"),
                ("use_gazebo_link_target_phase", True),
                ("target_phase_link_name", "rotating_target::turntable"),
                ("odom_topic", "/agv/odom"),
                ("cmd_vel_topic", "/agv/cmd_vel"),
                ("use_nav2_approach_return", True),
                ("navigate_action_name", "/navigate_to_pose"),
                ("nav_goal_frame", "map"),
                ("nav_goal_timeout", 120.0),
                ("use_fallback_target_pose", True),
                ("fallback_target_x", 4.8),
                ("fallback_target_y", 1.6),
                ("fallback_target_yaw", 0.0),
                ("target_state_timeout", 2.0),
                ("approach_tolerance", 0.12),
                ("reconstruction_start_tolerance", 0.10),
                ("reconstruction_yaw_tolerance", 0.12),
                ("return_tolerance", 0.16),
                ("position_gain", 0.85),
                ("orbit_feedforward_gain", 1.0),
                ("heading_gain", 2.2),
                ("heading_feedforward_gain", 1.2),
                ("align_relative_angle_rate", 0.25),
                ("align_tolerance", 0.08),
                ("min_target_clearance_radius", 1.25),
                ("target_clearance_soft_margin", 0.35),
                ("target_clearance_gain", 1.8),
                ("max_linear_speed", 0.65),
                ("max_lateral_speed", 0.60),
                ("max_angular_speed", 0.90),
                ("face_target", True),
                ("target_lock_camera", "left_side_camera"),
                ("target_lock_camera_yaw_offset", 1.57079632679),
                ("target_lock_camera_offset_x", 0.030),
                ("target_lock_camera_offset_y", 0.252),
                ("docking_ring_radius", 0.515),
                ("docking_ring_view_distance", 0.90),
                ("target_phase_lead_time", 0.0),
                ("use_perceived_phase_correction", False),
                ("orbit_phase_velocity_gain", 0.45),
                ("visual_orbit_servo_gain", 0.0),
                ("max_orbit_velocity_correction", 0.25),
                ("use_camera_normal_lock", True),
                ("visual_error_topic", "/target/visual_error"),
                ("docking_ring_confidence_topic", "/target/docking_ring_confidence"),
                ("stop_for_reconstruction", True),
                ("reconstruction_duration", 16.0),
                ("reconstruction_min_confidence", 0.12),
                ("reconstruction_require_confidence", False),
                ("reconstruction_confidence_timeout", 8.0),
                ("use_visual_ring_servo", True),
                ("visual_ring_servo_gain", 0.20),
                ("visual_ring_servo_timeout", 1.6),
                ("use_holonomic_planar_control", True),
                ("stop_after_return", True),
                ("log_period", 1.0),
            ],
        )

        self.target_name = self.get_parameter("target_name").value
        self.configured_target_omega = float(
            self.get_parameter("target_angular_velocity").value
        )
        self.use_configured_omega_prior = bool(
            self.get_parameter("use_configured_target_omega_prior").value
        )
        self.reference_omega_scale = float(
            self.get_parameter("target_angular_velocity_reference_scale").value
        )
        self.reference_omega_bias = float(
            self.get_parameter("target_angular_velocity_reference_bias").value
        )
        if self.use_configured_omega_prior:
            self.target_omega = (
                self.configured_target_omega * self.reference_omega_scale
                + self.reference_omega_bias
            )
        else:
            self.target_omega = self.reference_omega_bias
        self.use_perceived_omega = bool(
            self.get_parameter("use_perceived_target_omega").value
        )
        self.perceived_omega_timeout = float(
            self.get_parameter("perceived_omega_timeout").value
        )
        self.use_perceived_phase = bool(
            self.get_parameter("use_perceived_target_phase").value
        )
        self.use_perceived_phase_as_orbit_clock = bool(
            self.get_parameter("use_perceived_phase_as_orbit_clock").value
        )
        self.perceived_phase_timeout = float(
            self.get_parameter("perceived_phase_timeout").value
        )
        self.phase_min_confidence_for_control = float(
            self.get_parameter("phase_min_confidence_for_control").value
        )
        self.phase_filter_alpha = float(
            self.get_parameter("phase_filter_alpha").value
        )
        self.max_phase_innovation = float(
            self.get_parameter("max_phase_innovation").value
        )
        self.visual_min_confidence_for_control = float(
            self.get_parameter("visual_min_confidence_for_control").value
        )
        self.visual_error_filter_alpha = float(
            self.get_parameter("visual_error_filter_alpha").value
        )
        self.max_visual_bearing_error = float(
            self.get_parameter("max_visual_bearing_error").value
        )
        self.max_perceived_omega = float(self.get_parameter("max_perceived_omega").value)
        self.omega_initial_alpha = float(
            self.get_parameter("omega_initial_filter_alpha").value
        )
        self.omega_follow_alpha = float(
            self.get_parameter("omega_follow_filter_alpha").value
        )
        self.omega_fit_min_confidence = float(
            self.get_parameter("omega_fit_min_confidence").value
        )
        self.omega_fit_min_samples = int(
            self.get_parameter("omega_fit_min_samples").value
        )
        self.omega_fit_min_duration = float(
            self.get_parameter("omega_fit_min_duration").value
        )
        self.omega_fit_max_residual = float(
            self.get_parameter("omega_fit_max_residual").value
        )
        self.omega_fit_max_prior_deviation = float(
            self.get_parameter("omega_fit_max_prior_deviation").value
        )
        self.omega_measurement_max_deviation = float(
            self.get_parameter("omega_measurement_max_deviation").value
        )
        self.reject_opposite_direction_omega = bool(
            self.get_parameter("reject_opposite_direction_omega").value
        )
        self.use_raw_phase_for_omega_fit = bool(
            self.get_parameter("use_raw_phase_for_omega_fit").value
        )
        self.phase_correction_gain = float(
            self.get_parameter("phase_correction_gain").value
        )
        self.use_ring_normal_lock = bool(
            self.get_parameter("use_docking_ring_normal_lock").value
        )
        self.use_fixed_staging = bool(
            self.get_parameter("use_fixed_reconstruction_staging").value
        )
        self.reconstruction_staging_phase = float(
            self.get_parameter("reconstruction_staging_phase").value
        )
        self.orbit_radius = float(self.get_parameter("orbit_radius").value)
        self.relative_angle = float(self.get_parameter("relative_angle").value)
        self.active_relative_angle = self.relative_angle
        self.orbit_duration = float(self.get_parameter("orbit_duration").value)
        self.startup_delay = float(self.get_parameter("startup_delay").value)
        self.control_rate = float(self.get_parameter("control_rate").value)
        self.approach_tolerance = float(self.get_parameter("approach_tolerance").value)
        self.reconstruction_start_tolerance = float(
            self.get_parameter("reconstruction_start_tolerance").value
        )
        self.reconstruction_yaw_tolerance = float(
            self.get_parameter("reconstruction_yaw_tolerance").value
        )
        self.return_tolerance = float(self.get_parameter("return_tolerance").value)
        self.position_gain = float(self.get_parameter("position_gain").value)
        self.feedforward_gain = float(
            self.get_parameter("orbit_feedforward_gain").value
        )
        self.heading_gain = float(self.get_parameter("heading_gain").value)
        self.heading_feedforward_gain = float(
            self.get_parameter("heading_feedforward_gain").value
        )
        self.align_relative_angle_rate = float(
            self.get_parameter("align_relative_angle_rate").value
        )
        self.align_tolerance = float(self.get_parameter("align_tolerance").value)
        self.min_target_clearance = float(
            self.get_parameter("min_target_clearance_radius").value
        )
        self.target_clearance_soft_margin = float(
            self.get_parameter("target_clearance_soft_margin").value
        )
        self.target_clearance_gain = float(
            self.get_parameter("target_clearance_gain").value
        )
        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        self.max_lateral_speed = float(self.get_parameter("max_lateral_speed").value)
        self.max_angular_speed = float(self.get_parameter("max_angular_speed").value)
        self.face_target = bool(self.get_parameter("face_target").value)
        self.target_lock_camera = self.get_parameter("target_lock_camera").value
        self.camera_yaw_offset = float(
            self.get_parameter("target_lock_camera_yaw_offset").value
        )
        self.camera_offset_x = float(
            self.get_parameter("target_lock_camera_offset_x").value
        )
        self.camera_offset_y = float(
            self.get_parameter("target_lock_camera_offset_y").value
        )
        self.docking_ring_radius = float(
            self.get_parameter("docking_ring_radius").value
        )
        self.docking_ring_view_distance = float(
            self.get_parameter("docking_ring_view_distance").value
        )
        self.target_phase_lead_time = float(
            self.get_parameter("target_phase_lead_time").value
        )
        self.use_perceived_phase_correction = bool(
            self.get_parameter("use_perceived_phase_correction").value
        )
        self.orbit_phase_velocity_gain = float(
            self.get_parameter("orbit_phase_velocity_gain").value
        )
        self.visual_orbit_servo_gain = float(
            self.get_parameter("visual_orbit_servo_gain").value
        )
        self.max_orbit_velocity_correction = float(
            self.get_parameter("max_orbit_velocity_correction").value
        )
        self.use_camera_normal_lock = bool(
            self.get_parameter("use_camera_normal_lock").value
        )
        self.stop_for_reconstruction = bool(
            self.get_parameter("stop_for_reconstruction").value
        )
        self.reconstruction_duration = float(
            self.get_parameter("reconstruction_duration").value
        )
        self.reconstruction_min_confidence = float(
            self.get_parameter("reconstruction_min_confidence").value
        )
        self.reconstruction_require_confidence = bool(
            self.get_parameter("reconstruction_require_confidence").value
        )
        self.reconstruction_confidence_timeout = float(
            self.get_parameter("reconstruction_confidence_timeout").value
        )
        self.use_visual_servo = bool(
            self.get_parameter("use_visual_ring_servo").value
        )
        self.visual_servo_gain = float(
            self.get_parameter("visual_ring_servo_gain").value
        )
        self.visual_servo_timeout = float(
            self.get_parameter("visual_ring_servo_timeout").value
        )
        self.use_holonomic = bool(
            self.get_parameter("use_holonomic_planar_control").value
        )
        self.stop_after_return = bool(self.get_parameter("stop_after_return").value)
        self.log_period = float(self.get_parameter("log_period").value)
        self.use_nav2 = bool(self.get_parameter("use_nav2_approach_return").value)
        self.nav_goal_frame = self.get_parameter("nav_goal_frame").value
        self.nav_goal_timeout = float(self.get_parameter("nav_goal_timeout").value)
        self.use_fallback_target_pose = bool(
            self.get_parameter("use_fallback_target_pose").value
        )
        self.fallback_target_pose = Pose2D(
            float(self.get_parameter("fallback_target_x").value),
            float(self.get_parameter("fallback_target_y").value),
            float(self.get_parameter("fallback_target_yaw").value),
        )
        self.target_state_timeout = float(
            self.get_parameter("target_state_timeout").value
        )

        model_states_topic = self.get_parameter("model_states_topic").value
        link_states_topic = self.get_parameter("link_states_topic").value
        self.use_gazebo_link_phase = bool(
            self.get_parameter("use_gazebo_link_target_phase").value
        )
        self.target_phase_link_name = self.get_parameter("target_phase_link_name").value
        odom_topic = self.get_parameter("odom_topic").value
        cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        navigate_action_name = self.get_parameter("navigate_action_name").value
        omega_topic = self.get_parameter("target_angular_velocity_topic").value
        phase_topic = self.get_parameter("target_phase_topic").value
        visual_error_topic = self.get_parameter("visual_error_topic").value
        confidence_topic = self.get_parameter("docking_ring_confidence_topic").value

        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.create_subscription(ModelStates, model_states_topic, self.on_model_states, 10)
        self.create_subscription(LinkStates, link_states_topic, self.on_link_states, 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
        self.create_subscription(Float64, omega_topic, self.on_perceived_omega, 10)
        self.create_subscription(Float64, phase_topic, self.on_perceived_phase, 10)
        self.create_subscription(Point, visual_error_topic, self.on_visual_error, 10)
        self.create_subscription(Float64, confidence_topic, self.on_ring_confidence, 10)
        self.nav_client = ActionClient(self, NavigateToPose, navigate_action_name)
        self.timer = self.create_timer(1.0 / self.control_rate, self.tick)

        self.target_pose = None
        self.target_pose_source = "none"
        self.robot_pose = None
        self.home_pose = None
        self.mission_started_at = None
        self.orbit_started_at = None
        self.state = "waiting"
        self.last_state = None
        self.last_log_time = self.get_clock().now()
        self.last_wait_log_time = self.get_clock().now()
        self.last_model_states_time = None
        self.target_link_phase = None
        self.last_link_states_time = None
        self.seen_model_states = False
        self.logged_first_command = False
        self.perceived_omega = None
        self.last_perceived_omega_time = None
        self.perceived_phase = None
        self.last_perceived_phase_time = None
        self.raw_perceived_phase = None
        self.last_rejected_phase_time = None
        self.last_rejected_phase_reason = None
        self.last_measured_phase = None
        self.last_measured_phase_time = None
        self.estimated_target_omega = self.target_omega
        self.omega_reference_locked = False
        self.last_omega_update_time = None
        self.phase_samples = []
        self.visual_bearing_error = None
        self.last_visual_error_time = None
        self.ring_confidence = None
        self.last_ring_confidence_time = None
        self.reconstruction_started_at = None
        self.integrated_target_phase = None
        self.last_phase_update_time = None
        self.nav_goal_future = None
        self.nav_goal_handle = None
        self.nav_result_future = None
        self.nav_result_status = None
        self.nav_goal_started_at = None
        self.nav_goal_label = None
        self.last_phase_velocity_correction = 0.0
        self.last_visual_velocity_correction = 0.0
        self.last_visual_yaw_correction = 0.0

        self.get_logger().info(
            f"Orbit mission ready: target={self.target_name}, "
            f"radius={self.orbit_radius:.2f}m, "
            f"configured_omega_prior={self.use_configured_omega_prior}, "
            f"configured_omega={self.configured_target_omega:.3f}rad/s, "
            f"reference_omega={self.target_omega:.3f}rad/s, "
            f"docking_ring_radius={self.docking_ring_radius:.2f}m, "
            f"lock_camera={self.target_lock_camera}, "
            f"stop_for_reconstruction={self.stop_for_reconstruction}, "
            f"perceived_omega={self.use_perceived_omega}, "
            f"perceived_phase={self.use_perceived_phase}, "
            f"perceived_phase_clock={self.use_perceived_phase_as_orbit_clock}, "
            f"ring_normal_lock={self.use_ring_normal_lock}, "
            f"fixed_staging={self.use_fixed_staging}, "
            f"gazebo_link_phase={self.use_gazebo_link_phase}, "
            f"omega_ref={self.estimated_target_omega:.2f}rad/s"
        )

    def on_model_states(self, msg):
        self.seen_model_states = True
        self.last_model_states_time = self.get_clock().now()
        index = self.find_target_index(msg.name)
        if index is None:
            return
        pose = msg.pose[index]
        yaw = self.yaw_from_quaternion(pose.orientation)
        self.target_pose = Pose2D(pose.position.x, pose.position.y, yaw)
        if self.target_pose_source != "gazebo":
            self.get_logger().info(
                f"Using Gazebo target pose from model '{msg.name[index]}'"
            )
        self.target_pose_source = "gazebo"

    def on_link_states(self, msg):
        if not self.use_gazebo_link_phase:
            return
        index = self.find_link_index(msg.name)
        if index is None:
            return
        yaw = self.yaw_from_quaternion(msg.pose[index].orientation)
        self.target_link_phase = self.wrap_angle(yaw)
        self.last_link_states_time = self.get_clock().now()

    def on_odom(self, msg):
        pose = msg.pose.pose
        yaw = self.yaw_from_quaternion(pose.orientation)
        self.robot_pose = Pose2D(pose.position.x, pose.position.y, yaw)
        if self.home_pose is None:
            self.home_pose = self.robot_pose

    def on_perceived_omega(self, msg):
        now = self.get_clock().now()
        if not self.omega_reference_locked:
            return
        self.update_omega_reference(float(msg.data), now, "perception")

    def on_perceived_phase(self, msg):
        if not self.use_perceived_phase:
            return
        now = self.get_clock().now()
        raw_phase = self.wrap_angle(float(msg.data))
        stamp = now.nanoseconds * 1e-9
        accepted, reason = self.accept_perceived_phase(raw_phase, now)
        if not accepted:
            self.last_rejected_phase_time = now
            self.last_rejected_phase_reason = reason
            return

        phase = self.filtered_phase(raw_phase, now)
        if self.last_measured_phase is not None and self.last_measured_phase_time is not None:
            dt = stamp - self.last_measured_phase_time
            if dt > 1e-3:
                measured_omega = self.wrap_angle(phase - self.last_measured_phase) / dt
                if self.omega_reference_locked:
                    self.update_omega_reference(measured_omega, now, "phase")
        self.last_measured_phase = phase
        self.last_measured_phase_time = stamp
        self.raw_perceived_phase = raw_phase
        self.perceived_phase = phase
        self.last_perceived_phase_time = now
        sample_phase = raw_phase if self.use_raw_phase_for_omega_fit else phase
        self.record_phase_sample(stamp, sample_phase, now)
        if (
            self.integrated_target_phase is None
            and self.use_perceived_phase_as_orbit_clock
            and self.omega_reference_locked
        ):
            self.integrated_target_phase = phase
            self.last_phase_update_time = now

    def on_visual_error(self, msg):
        now = self.get_clock().now()
        if not self.has_control_confidence(now, self.visual_min_confidence_for_control):
            return
        raw_error = self.clamp(
            float(msg.z),
            -abs(self.max_visual_bearing_error),
            abs(self.max_visual_bearing_error),
        )
        alpha = self.clamp(self.visual_error_filter_alpha, 0.0, 1.0)
        if self.visual_bearing_error is None or self.last_visual_error_time is None:
            self.visual_bearing_error = raw_error
        else:
            self.visual_bearing_error = (
                (1.0 - alpha) * self.visual_bearing_error + alpha * raw_error
            )
        self.last_visual_error_time = self.get_clock().now()

    def on_ring_confidence(self, msg):
        self.ring_confidence = float(msg.data)
        now = self.get_clock().now()
        self.last_ring_confidence_time = now
        if self.perceived_phase is not None:
            self.record_phase_sample(
                now.nanoseconds * 1e-9,
                self.perceived_phase,
                now,
            )

    def tick(self):
        now = self.get_clock().now()
        self.update_fallback_target_pose(now)
        if self.target_pose is None or self.robot_pose is None or self.home_pose is None:
            self.publish_stop()
            self.log_waiting(now)
            return
        self.update_integrated_target_phase(now)

        if self.mission_started_at is None:
            self.mission_started_at = now
            self.transition("startup")

        if now - self.mission_started_at < Duration(seconds=self.startup_delay):
            self.publish_stop()
            return

        if self.state == "startup":
            self.transition("navigate_to_orbit" if self.use_nav2 else "approach")

        if self.state == "navigate_to_orbit":
            desired = self.desired_approach_pose(now)
            if self.nav_goal_label is None:
                self.send_nav_goal(desired, "orbit staging")
            status = self.consume_nav_status(now)
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.publish_stop()
                self.lock_current_orbit_phase(now)
                self.clear_nav_goal()
                self.start_reconstruction_or_align()
            elif status in (
                GoalStatus.STATUS_ABORTED,
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_UNKNOWN,
            ):
                self.get_logger().warn(
                    "Nav2 did not reach orbit staging point; falling back to direct approach"
                )
                self.cancel_nav_goal()
                self.transition("approach")
            self.periodic_log(now, desired, self.distance_xy(self.robot_pose, desired))
            return

        if self.state == "approach":
            desired = self.desired_approach_pose(now)
            distance = self.distance_xy(self.robot_pose, desired)
            self.publish_tracking_command(desired, face_point=self.docking_ring_pose(now))
            if distance < self.approach_tolerance:
                self.lock_current_orbit_phase(now)
                self.start_reconstruction_or_align()
            self.periodic_log(now, desired, distance)
            return

        if self.state == "prepare_reconstruction":
            desired = self.desired_approach_pose(now)
            distance = self.distance_xy(self.robot_pose, desired)
            self.publish_tracking_command(
                desired,
                face_point=self.docking_ring_pose(now),
                world_velocity=self.perception_locked_world_velocity(now),
            )
            if self.reconstruction_camera_ready(desired):
                self.begin_reconstruction(now)
            self.periodic_log(now, desired, distance)
            return

        if self.state == "reconstruct_target":
            desired = self.desired_approach_pose(now)
            self.publish_tracking_command(
                desired,
                face_point=self.docking_ring_pose(now),
                world_velocity=self.perception_locked_world_velocity(now),
            )
            if self.reconstruction_ready(now):
                self.reconstruction_started_at = None
                self.lock_omega_reference()
                self.transition("align_docking_ring")
            self.periodic_reconstruction_log(now)
            return

        if self.state == "align_docking_ring":
            aligned = self.update_alignment_angle()
            desired = self.desired_orbit_pose(now)
            distance = self.distance_xy(self.robot_pose, desired)
            self.publish_tracking_command(
                desired,
                face_point=self.docking_ring_pose(now),
                world_velocity=self.orbit_world_velocity(now),
                angular_velocity=self.orbit_yaw_velocity(now),
            )
            if aligned and distance < self.approach_tolerance:
                self.orbit_started_at = now
                self.transition("orbit")
            self.periodic_log(now, desired, distance)
            return

        if self.state == "orbit":
            desired = self.desired_orbit_pose(now)
            distance = self.distance_xy(self.robot_pose, desired)
            self.publish_tracking_command(
                desired,
                face_point=self.docking_ring_pose(now),
                world_velocity=self.orbit_world_velocity(now),
                angular_velocity=self.orbit_yaw_velocity(now),
            )
            if now - self.orbit_started_at >= Duration(seconds=self.orbit_duration):
                self.clear_nav_goal()
                self.transition("navigate_home" if self.use_nav2 else "return")
            self.periodic_log(now, desired, distance)
            return

        if self.state == "navigate_home":
            desired = self.home_pose
            if self.nav_goal_label is None:
                self.send_nav_goal(desired, "home")
            status = self.consume_nav_status(now)
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.publish_stop()
                self.clear_nav_goal()
                self.transition("done")
            elif status in (
                GoalStatus.STATUS_ABORTED,
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_UNKNOWN,
            ):
                self.get_logger().warn(
                    "Nav2 did not reach home; falling back to direct return"
                )
                self.cancel_nav_goal()
                self.transition("return")
            self.periodic_log(now, desired, self.distance_xy(self.robot_pose, desired))
            return

        if self.state == "return":
            desired = self.home_pose
            distance = self.distance_xy(self.robot_pose, desired)
            self.publish_tracking_command(desired, desired_yaw=self.home_pose.yaw)
            if distance < self.return_tolerance:
                self.transition("done")
            self.periodic_log(now, desired, distance)
            return

        if self.state == "done":
            if self.stop_after_return:
                self.publish_stop()

    def desired_orbit_pose(self, now):
        ring_phase = self.predicted_target_phase(now)
        if self.use_ring_normal_lock:
            orbit_phase = ring_phase
        else:
            orbit_phase = self.wrap_angle(ring_phase + self.active_relative_angle)
        return self.desired_pose_from_phases(ring_phase, orbit_phase)

    def desired_approach_pose(self, now):
        if self.use_ring_normal_lock:
            if self.should_hold_fixed_observation_pose():
                phase = self.wrap_angle(self.reconstruction_staging_phase)
                return self.desired_pose_from_phases(phase, phase)
            ring_phase = self.predicted_target_phase(now)
            return self.desired_pose_from_phases(ring_phase, ring_phase)

        dx = self.robot_pose.x - self.target_pose.x
        dy = self.robot_pose.y - self.target_pose.y
        if math.hypot(dx, dy) < 0.05:
            orbit_phase = self.target_phase(now)
        else:
            orbit_phase = math.atan2(dy, dx)
        return self.desired_pose_from_phases(
            self.predicted_target_phase(now), orbit_phase
        )

    def orbit_world_velocity(self, now):
        ring_phase = self.predicted_target_phase(now)
        omega = self.orbit_command_omega(now)
        dt = max(0.05, 1.0 / max(1.0, self.control_rate))
        future_ring_phase = self.wrap_angle(ring_phase + omega * dt)
        orbit_phase = ring_phase
        future_orbit_phase = future_ring_phase
        if not self.use_ring_normal_lock:
            orbit_phase = self.wrap_angle(ring_phase + self.active_relative_angle)
            future_orbit_phase = self.wrap_angle(
                future_ring_phase + self.active_relative_angle
            )
        pose_now = self.desired_pose_from_phases(
            ring_phase,
            orbit_phase,
        )
        pose_future = self.desired_pose_from_phases(
            future_ring_phase,
            future_orbit_phase,
        )
        vx = (pose_future.x - pose_now.x) / dt
        vy = (pose_future.y - pose_now.y) / dt
        return vx * self.feedforward_gain, vy * self.feedforward_gain

    def orbit_yaw_velocity(self, now):
        if not self.use_ring_normal_lock:
            return 0.0
        return self.orbit_command_omega(now) * self.heading_feedforward_gain

    def orbit_command_omega(self, now):
        base = self.current_target_omega(now)
        phase_correction = self.phase_velocity_correction(now)
        visual_correction = self.visual_velocity_correction(now)
        correction = self.clamp(
            phase_correction + visual_correction,
            -abs(self.max_orbit_velocity_correction),
            abs(self.max_orbit_velocity_correction),
        )
        if abs(phase_correction + visual_correction) > abs(correction):
            scale = correction / (phase_correction + visual_correction)
            phase_correction *= scale
            visual_correction *= scale
        self.last_phase_velocity_correction = phase_correction
        self.last_visual_velocity_correction = visual_correction
        return base + correction

    def phase_velocity_correction(self, now):
        if not self.has_fresh_perceived_phase(now):
            return 0.0
        if self.integrated_target_phase is None:
            return 0.0
        error = self.wrap_angle(self.perceived_phase - self.integrated_target_phase)
        return self.orbit_phase_velocity_gain * error

    def visual_velocity_correction(self, now):
        if not self.use_visual_servo:
            return 0.0
        if self.visual_bearing_error is None or self.last_visual_error_time is None:
            return 0.0
        if now - self.last_visual_error_time > Duration(
            seconds=self.visual_servo_timeout
        ):
            return 0.0
        return self.visual_orbit_servo_gain * self.visual_bearing_error

    def perception_locked_world_velocity(self, now):
        if self.should_hold_fixed_observation_pose():
            return None
        if not self.has_fresh_perceived_phase(now):
            return None
        return self.orbit_world_velocity(now)

    def should_hold_fixed_observation_pose(self):
        if not self.use_fixed_staging:
            return False
        return self.state in (
            "navigate_to_orbit",
            "approach",
            "prepare_reconstruction",
            "reconstruct_target",
        )

    def target_phase(self, now):
        return self.wrap_angle(
            self.current_target_phase(now) + self.active_relative_angle
        )

    def predicted_target_phase(self, now):
        phase = self.current_target_phase(now)
        lead = max(0.0, self.target_phase_lead_time)
        return self.wrap_angle(
            phase + self.current_target_omega(now) * lead
        )

    def current_target_phase(self, now):
        if self.has_fresh_gazebo_link_phase(now):
            return self.target_link_phase
        self.update_integrated_target_phase(now)
        return self.integrated_target_phase

    def has_fresh_gazebo_link_phase(self, now):
        if not self.use_gazebo_link_phase:
            return False
        if self.target_link_phase is None or self.last_link_states_time is None:
            return False
        return now - self.last_link_states_time <= Duration(
            seconds=self.target_state_timeout
        )

    def desired_pose_from_phases(self, ring_phase, orbit_phase):
        ring = self.docking_ring_pose_from_phase(ring_phase)
        if not self.use_camera_normal_lock:
            x = self.target_pose.x + self.orbit_radius * math.cos(orbit_phase)
            y = self.target_pose.y + self.orbit_radius * math.sin(orbit_phase)
            yaw = self.camera_locked_yaw_to_point(x, y, ring)
            return Pose2D(x, y, yaw)

        camera_radius = self.docking_ring_radius + self.docking_ring_view_distance
        camera_x = self.target_pose.x + camera_radius * math.cos(orbit_phase)
        camera_y = self.target_pose.y + camera_radius * math.sin(orbit_phase)
        yaw = self.wrap_angle(
            math.atan2(ring.y - camera_y, ring.x - camera_x)
            - self.camera_yaw_offset
        )
        robot_x, robot_y = self.robot_xy_from_camera_xy(camera_x, camera_y, yaw)
        return Pose2D(robot_x, robot_y, yaw)

    def lock_orbit_phase(self, now):
        self.lock_current_orbit_phase(now)

    def lock_current_orbit_phase(self, now):
        self.update_integrated_target_phase(now)
        if self.use_ring_normal_lock:
            self.active_relative_angle = 0.0
            self.get_logger().info("Locked orbit on docking ring normal")
            return
        camera_x, camera_y = self.camera_world_xy(
            self.robot_pose.x, self.robot_pose.y, self.robot_pose.yaw
        )
        current_phase = math.atan2(camera_y - self.target_pose.y, camera_x - self.target_pose.x)
        self.active_relative_angle = self.wrap_angle(
            current_phase - self.predicted_target_phase(now)
        )
        self.get_logger().info(
            f"Locked current orbit relative angle at {self.active_relative_angle:.2f} rad"
        )

    def update_alignment_angle(self):
        if self.use_ring_normal_lock:
            self.active_relative_angle = 0.0
            return True
        error = self.wrap_angle(self.relative_angle - self.active_relative_angle)
        max_step = max(0.0, self.align_relative_angle_rate) / max(1.0, self.control_rate)
        if abs(error) <= max(self.align_tolerance, max_step):
            self.active_relative_angle = self.wrap_angle(self.relative_angle)
            return True
        step = self.clamp(error, -max_step, max_step)
        self.active_relative_angle = self.wrap_angle(self.active_relative_angle + step)
        return False

    def start_reconstruction_or_align(self):
        if not self.stop_for_reconstruction:
            self.transition("align_docking_ring")
            return
        self.reconstruction_started_at = None
        self.publish_stop()
        self.transition("prepare_reconstruction")

    def begin_reconstruction(self, now):
        if self.reconstruction_started_at is not None:
            return
        self.phase_samples = []
        self.reconstruction_started_at = now
        self.get_logger().info(
            "Camera aligned for reconstruction; starting reconstruction timer"
        )
        self.transition("reconstruct_target")

    def reconstruction_camera_ready(self, desired):
        distance = self.distance_xy(self.robot_pose, desired)
        yaw_error = abs(self.wrap_angle(desired.yaw - self.robot_pose.yaw))
        return (
            distance <= self.reconstruction_start_tolerance
            and yaw_error <= self.reconstruction_yaw_tolerance
        )

    def reconstruction_ready(self, now):
        if self.reconstruction_started_at is None:
            return False
        elapsed = now - self.reconstruction_started_at
        if elapsed < Duration(seconds=self.reconstruction_duration):
            return False
        if self.reconstruction_min_confidence <= 0.0:
            return True
        if self.ring_confidence is None or self.last_ring_confidence_time is None:
            return self.reconstruction_ready_without_confidence("no confidence yet")
        if now - self.last_ring_confidence_time > Duration(
            seconds=self.reconstruction_confidence_timeout
        ):
            return self.reconstruction_ready_without_confidence("confidence timeout")
        if self.ring_confidence >= self.reconstruction_min_confidence:
            return True
        return self.reconstruction_ready_without_confidence(
            f"low confidence {self.ring_confidence:.2f}"
        )

    def reconstruction_ready_without_confidence(self, reason):
        if self.reconstruction_require_confidence:
            return False
        self.get_logger().warn(
            f"Continuing after reconstruction window with {reason}; "
            "following will use predicted target motion until perception recovers."
        )
        return True

    def record_phase_sample(self, stamp, phase, now):
        if self.state not in ("reconstruct_target", "align_docking_ring", "orbit"):
            return
        confidence = self.ring_confidence
        if (
            confidence is None
            or self.last_ring_confidence_time is None
            or now - self.last_ring_confidence_time
            > Duration(seconds=self.reconstruction_confidence_timeout)
        ):
            confidence = 0.0
        self.phase_samples.append((float(stamp), self.wrap_angle(phase), float(confidence)))
        max_age = max(self.reconstruction_duration + 2.0, self.omega_fit_min_duration + 2.0)
        self.phase_samples = [
            sample for sample in self.phase_samples if stamp - sample[0] <= max_age
        ]

    def fit_target_omega_from_phase_samples(self):
        samples = [
            sample
            for sample in self.phase_samples
            if sample[2] >= self.omega_fit_min_confidence
        ]
        samples.sort(key=lambda sample: sample[0])
        if len(samples) < max(2, self.omega_fit_min_samples):
            return None, f"only {len(samples)} high-confidence phase samples"

        times = [sample[0] for sample in samples]
        phases = [sample[1] for sample in samples]
        duration = times[-1] - times[0]
        if duration < self.omega_fit_min_duration:
            return None, f"sample window {duration:.1f}s is too short"

        unwrapped = [phases[0]]
        for phase in phases[1:]:
            unwrapped.append(unwrapped[-1] + self.wrap_angle(phase - unwrapped[-1]))

        latest_pair_omega = None
        latest_pair_duration = 0.0
        for index in range(1, len(samples)):
            dt_pair = times[index] - times[index - 1]
            if dt_pair <= 1e-3:
                continue
            latest_pair_duration = dt_pair
            latest_pair_omega = self.wrap_angle(phases[index] - phases[index - 1]) / dt_pair

        t0 = times[0]
        xs = [stamp - t0 for stamp in times]
        mean_x = sum(xs) / len(xs)
        mean_y = sum(unwrapped) / len(unwrapped)
        denom = sum((x - mean_x) ** 2 for x in xs)
        if denom <= 1e-9:
            return None, "phase samples have no time span"

        omega = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, unwrapped)) / denom
        intercept = mean_y - omega * mean_x
        residual = math.sqrt(
            sum((y - (intercept + omega * x)) ** 2 for x, y in zip(xs, unwrapped))
            / len(xs)
        )
        if abs(omega) > self.max_perceived_omega:
            return None, f"fit omega {omega:+.3f}rad/s exceeds limit"
        if not self.omega_has_expected_direction(omega):
            return None, (
                f"fit omega {omega:+.3f}rad/s has opposite direction from "
                f"reference prior {self.target_omega:+.3f}rad/s"
            )
        if residual > self.omega_fit_max_residual:
            pair_result = self.accept_latest_pair_omega(
                latest_pair_omega,
                latest_pair_duration,
                "fit residual is high",
            )
            if pair_result is not None:
                return pair_result
            return None, f"fit residual {residual:.3f}rad is too high"
        if (
            self.omega_fit_max_prior_deviation >= 0.0
            and abs(omega - self.target_omega) > self.omega_fit_max_prior_deviation
        ):
            pair_result = self.accept_latest_pair_omega(
                latest_pair_omega,
                latest_pair_duration,
                "window fit differs from prior",
            )
            if pair_result is not None:
                return pair_result
            return None, (
                f"fit omega {omega:+.3f}rad/s differs from reference prior "
                f"{self.target_omega:+.3f}rad/s"
            )
        return omega, (
            f"{len(samples)} samples over {duration:.1f}s, residual={residual:.3f}rad"
        )

    def accept_latest_pair_omega(self, omega, duration, reason):
        if omega is None:
            return None
        if duration < self.omega_fit_min_duration:
            return None
        if abs(omega) > self.max_perceived_omega:
            return None
        if not self.omega_has_expected_direction(omega):
            return None
        if (
            self.omega_fit_max_prior_deviation >= 0.0
            and abs(omega - self.target_omega) > self.omega_fit_max_prior_deviation
        ):
            return None
        return omega, (
            f"latest pair over {duration:.1f}s, omega={omega:+.3f}rad/s "
            f"accepted because {reason}"
        )

    def lock_omega_reference(self):
        if self.omega_reference_locked:
            return
        if not self.use_perceived_omega:
            self.estimated_target_omega = self.target_omega
            fit_status = "configured angular velocity is used"
        else:
            fitted_omega, fit_status = self.fit_target_omega_from_phase_samples()
            if fitted_omega is not None:
                self.estimated_target_omega = fitted_omega
            else:
                self.estimated_target_omega = self.target_omega
                self.get_logger().warn(
                    f"Could not fit reliable target omega from pointcloud matching ({fit_status}); "
                    f"using fallback omega {self.target_omega:+.3f} rad/s"
                )
        if self.perceived_phase is not None and not self.has_fresh_gazebo_link_phase(
            self.get_clock().now()
        ) and self.use_perceived_phase_as_orbit_clock:
            self.integrated_target_phase = self.perceived_phase
            self.last_phase_update_time = self.get_clock().now()
        self.omega_reference_locked = True
        self.get_logger().info(
            f"Initial target omega reference locked at "
            f"{self.estimated_target_omega:+.3f} rad/s ({fit_status})"
        )

    def periodic_reconstruction_log(self, now):
        if now - self.last_log_time < Duration(seconds=self.log_period):
            return
        confidence = "none" if self.ring_confidence is None else f"{self.ring_confidence:.2f}"
        elapsed = 0.0
        if self.reconstruction_started_at is not None:
            elapsed = (now - self.reconstruction_started_at).nanoseconds * 1e-9
        self.get_logger().info(
            f"state=reconstruct_target elapsed={elapsed:.1f}/"
            f"{self.reconstruction_duration:.1f}s confidence={confidence} "
            f"omega_ref={self.estimated_target_omega:+.3f}"
        )
        self.last_log_time = now

    def update_integrated_target_phase(self, now):
        if self.integrated_target_phase is None:
            if (
                self.use_perceived_phase_as_orbit_clock
                and self.omega_reference_locked
                and self.use_perceived_phase
                and self.perceived_phase is not None
            ):
                self.integrated_target_phase = self.perceived_phase
            else:
                elapsed = now.nanoseconds * 1e-9
                self.integrated_target_phase = self.wrap_angle(
                    self.target_pose.yaw + self.current_target_omega(now) * elapsed
                )
            self.last_phase_update_time = now
            return
        if self.last_phase_update_time is None:
            self.last_phase_update_time = now
            return
        dt = (now - self.last_phase_update_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        dt = min(dt, 0.2)
        self.integrated_target_phase = self.wrap_angle(
            self.integrated_target_phase + self.current_target_omega(now) * dt
        )
        if (
            self.use_perceived_phase_correction
            and self.use_perceived_phase_as_orbit_clock
            and self.has_fresh_perceived_phase(now)
            and not self.should_hold_fixed_observation_pose()
            and not self.has_fresh_gazebo_link_phase(now)
        ):
            correction = self.wrap_angle(self.perceived_phase - self.integrated_target_phase)
            gain = self.clamp(self.phase_correction_gain, 0.0, 1.0)
            self.integrated_target_phase = self.wrap_angle(
                self.integrated_target_phase + gain * correction
            )
        self.last_phase_update_time = now

    def current_target_omega(self, now):
        if self.has_fresh_gazebo_link_phase(now):
            return self.target_omega
        if not self.use_perceived_omega:
            return self.target_omega
        return self.estimated_target_omega

    def accept_perceived_phase(self, phase, now):
        if not self.has_control_confidence(now, self.phase_min_confidence_for_control):
            return False, "low confidence"
        if self.perceived_phase is None or self.last_perceived_phase_time is None:
            return True, "first phase"

        dt = (now - self.last_perceived_phase_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return True, "same stamp"
        if dt > self.perceived_phase_timeout:
            return True, "phase reacquired"

        predicted = self.wrap_angle(
            self.perceived_phase + self.current_target_omega(now) * dt
        )
        innovation = abs(self.wrap_angle(phase - predicted))
        expected_slack = abs(self.current_target_omega(now)) * dt * 2.0 + 0.18
        max_innovation = max(0.0, self.max_phase_innovation) + expected_slack
        if innovation > max_innovation:
            return (
                False,
                f"phase jump {innovation:.2f}rad exceeds {max_innovation:.2f}rad",
            )
        return True, "accepted"

    def filtered_phase(self, raw_phase, now):
        if self.perceived_phase is None or self.last_perceived_phase_time is None:
            return raw_phase
        dt = (now - self.last_perceived_phase_time).nanoseconds * 1e-9
        predicted = self.wrap_angle(
            self.perceived_phase + self.current_target_omega(now) * max(0.0, dt)
        )
        alpha = self.clamp(self.phase_filter_alpha, 0.0, 1.0)
        return self.wrap_angle(
            predicted + alpha * self.wrap_angle(raw_phase - predicted)
        )

    def has_fresh_perceived_phase(self, now):
        if not self.use_perceived_phase:
            return False
        if self.perceived_phase is None or self.last_perceived_phase_time is None:
            return False
        return now - self.last_perceived_phase_time <= Duration(
            seconds=self.perceived_phase_timeout
        )

    def has_control_confidence(self, now, min_confidence):
        if min_confidence <= 0.0:
            return True
        if self.ring_confidence is None or self.last_ring_confidence_time is None:
            return False
        if now - self.last_ring_confidence_time > Duration(
            seconds=self.reconstruction_confidence_timeout
        ):
            return False
        return self.ring_confidence >= min_confidence

    def update_omega_reference(self, measured_omega, now, source):
        if not self.use_perceived_omega:
            return
        if not math.isfinite(measured_omega):
            return
        if abs(measured_omega) > self.max_perceived_omega:
            return
        if not self.omega_has_expected_direction(measured_omega):
            return
        if (
            self.omega_reference_locked
            and abs(measured_omega - self.estimated_target_omega)
            > self.omega_measurement_max_deviation
        ):
            return

        alpha = self.omega_follow_alpha if self.omega_reference_locked else self.omega_initial_alpha
        alpha = self.clamp(alpha, 0.0, 1.0)
        self.estimated_target_omega = (
            (1.0 - alpha) * self.estimated_target_omega + alpha * measured_omega
        )
        self.perceived_omega = measured_omega
        self.last_perceived_omega_time = now
        self.last_omega_update_time = now

    def omega_has_expected_direction(self, omega):
        if not self.reject_opposite_direction_omega:
            return True
        if not self.use_configured_omega_prior:
            return True
        if abs(self.target_omega) <= 1e-6 or abs(omega) <= 1e-6:
            return True
        return math.copysign(1.0, omega) == math.copysign(1.0, self.target_omega)

    def publish_tracking_command(
        self,
        desired,
        face_point=None,
        desired_yaw=None,
        world_velocity=None,
        angular_velocity=0.0,
    ):
        dx = desired.x - self.robot_pose.x
        dy = desired.y - self.robot_pose.y
        vx_world = self.position_gain * dx
        vy_world = self.position_gain * dy
        if world_velocity is not None:
            vx_world += world_velocity[0]
            vy_world += world_velocity[1]
        vx_world, vy_world = self.apply_target_clearance(vx_world, vy_world)

        cmd = Twist()
        if self.use_holonomic:
            cmd.linear.x, cmd.linear.y = self.world_to_body_vector(vx_world, vy_world)
            cmd.linear.x = self.clamp(
                cmd.linear.x, -self.max_linear_speed, self.max_linear_speed
            )
            cmd.linear.y = self.clamp(
                cmd.linear.y, -self.max_lateral_speed, self.max_lateral_speed
            )
        else:
            desired_heading = math.atan2(dy, dx)
            heading_error = self.wrap_angle(desired_heading - self.robot_pose.yaw)
            distance = math.hypot(dx, dy)
            cmd.linear.x = self.clamp(
                self.position_gain * distance * max(0.0, math.cos(heading_error)),
                -self.max_linear_speed,
                self.max_linear_speed,
            )

        if desired_yaw is None:
            if self.face_target and face_point is not None:
                desired_yaw = self.camera_locked_yaw_to_point(
                    self.robot_pose.x, self.robot_pose.y, face_point
                )
            else:
                desired_yaw = desired.yaw
        desired_yaw = self.apply_visual_ring_servo(desired_yaw)
        yaw_error = self.wrap_angle(desired_yaw - self.robot_pose.yaw)
        cmd.angular.z = self.clamp(
            angular_velocity + self.heading_gain * yaw_error,
            -self.max_angular_speed,
            self.max_angular_speed,
        )
        if not self.logged_first_command:
            self.get_logger().info(
                f"Publishing cmd_vel: x={cmd.linear.x:.2f}, y={cmd.linear.y:.2f}, "
                f"yaw={cmd.angular.z:.2f}"
            )
            self.logged_first_command = True
        self.cmd_pub.publish(cmd)

    def world_to_body_vector(self, vx, vy):
        cos_yaw = math.cos(self.robot_pose.yaw)
        sin_yaw = math.sin(self.robot_pose.yaw)
        body_x = cos_yaw * vx + sin_yaw * vy
        body_y = -sin_yaw * vx + cos_yaw * vy
        return body_x, body_y

    def apply_target_clearance(self, vx, vy):
        if self.target_pose is None or self.robot_pose is None:
            return vx, vy
        dx = self.robot_pose.x - self.target_pose.x
        dy = self.robot_pose.y - self.target_pose.y
        distance = math.hypot(dx, dy)
        if distance <= 1e-4:
            return vx, vy

        ux = dx / distance
        uy = dy / distance
        radial_speed = vx * ux + vy * uy
        soft_radius = self.min_target_clearance + max(
            0.0, self.target_clearance_soft_margin
        )
        if distance < soft_radius and radial_speed < 0.0:
            inward_scale = self.clamp(
                (distance - self.min_target_clearance)
                / max(1e-3, soft_radius - self.min_target_clearance),
                0.0,
                1.0,
            )
            vx += radial_speed * (inward_scale - 1.0) * ux
            vy += radial_speed * (inward_scale - 1.0) * uy

        if distance >= self.min_target_clearance:
            return vx, vy

        radial_speed = vx * ux + vy * uy
        if radial_speed < 0.0:
            vx -= radial_speed * ux
            vy -= radial_speed * uy

        push = self.target_clearance_gain * (self.min_target_clearance - distance)
        vx += push * ux
        vy += push * uy
        return vx, vy

    def transition(self, new_state):
        if new_state == self.state:
            return
        self.state = new_state
        self.get_logger().info(f"Orbit mission state -> {new_state}")

    def update_fallback_target_pose(self, now):
        if not self.use_fallback_target_pose:
            return
        if self.target_pose_source == "gazebo" and self.last_model_states_time is not None:
            if now - self.last_model_states_time <= Duration(
                seconds=self.target_state_timeout
            ):
                return
        if self.target_pose_source == "fallback":
            return
        self.target_pose = self.fallback_target_pose
        self.target_pose_source = "fallback"
        if self.seen_model_states:
            self.get_logger().warn(
                f"Could not match target '{self.target_name}' in /gazebo/model_states; "
                f"using fallback target pose ({self.target_pose.x:.2f}, "
                f"{self.target_pose.y:.2f})."
            )
        else:
            self.get_logger().warn(
                f"No Gazebo model state received yet; using fallback target pose "
                f"({self.target_pose.x:.2f}, {self.target_pose.y:.2f})."
            )

    def log_waiting(self, now):
        if now - self.last_wait_log_time < Duration(seconds=self.log_period):
            return
        missing = []
        if self.target_pose is None:
            missing.append("target pose")
        if self.robot_pose is None:
            missing.append("odom")
        if self.home_pose is None:
            missing.append("home pose")
        self.get_logger().warn(
            f"Waiting for {', '.join(missing)} before starting orbit mission"
        )
        self.last_wait_log_time = now

    def find_target_index(self, names):
        for index, name in enumerate(names):
            if name == self.target_name:
                return index
            if name.endswith(f"::{self.target_name}"):
                return index
            if name.split("::")[-1] == self.target_name:
                return index
        return None

    def find_link_index(self, names):
        candidates = (
            self.target_phase_link_name,
            f"{self.target_name}::{self.target_phase_link_name}",
            f"{self.target_name}::turntable",
        )
        for index, name in enumerate(names):
            tail = name.split("::")[-1]
            for candidate in candidates:
                if name == candidate or name.endswith(f"::{candidate}"):
                    return index
            if tail == "turntable" and self.target_name in name:
                return index
        return None

    def send_nav_goal(self, pose, label):
        if not self.nav_client.wait_for_server(timeout_sec=0.0):
            self.periodic_nav_wait_log(label)
            return

        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose_stamped(pose)
        self.nav_goal_future = self.nav_client.send_goal_async(goal)
        self.nav_goal_future.add_done_callback(self.on_nav_goal_response)
        self.nav_result_future = None
        self.nav_result_status = None
        self.nav_goal_started_at = self.get_clock().now()
        self.nav_goal_label = label
        self.get_logger().info(
            f"Sent Nav2 goal for {label}: "
            f"({pose.x:.2f}, {pose.y:.2f}, yaw={pose.yaw:.2f})"
        )

    def on_nav_goal_response(self, future):
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().warn(f"Nav2 goal request failed: {exc}")
            self.nav_result_status = GoalStatus.STATUS_UNKNOWN
            return
        if not goal_handle.accepted:
            self.get_logger().warn("Nav2 goal was rejected")
            self.nav_result_status = GoalStatus.STATUS_ABORTED
            return
        self.get_logger().info("Nav2 goal accepted")
        self.nav_goal_handle = goal_handle
        self.nav_result_future = goal_handle.get_result_async()
        self.nav_result_future.add_done_callback(self.on_nav_result)

    def on_nav_result(self, future):
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().warn(f"Nav2 result failed: {exc}")
            self.nav_result_status = GoalStatus.STATUS_UNKNOWN
            return
        self.nav_result_status = result.status

    def consume_nav_status(self, now):
        if self.nav_result_status is not None:
            return self.nav_result_status
        if self.nav_goal_started_at is not None:
            if now - self.nav_goal_started_at > Duration(seconds=self.nav_goal_timeout):
                self.get_logger().warn(
                    f"Nav2 goal '{self.nav_goal_label}' timed out after "
                    f"{self.nav_goal_timeout:.1f}s"
                )
                return GoalStatus.STATUS_ABORTED
        return None

    def periodic_nav_wait_log(self, label):
        now = self.get_clock().now()
        if now - self.last_wait_log_time < Duration(seconds=self.log_period):
            return
        self.get_logger().warn(f"Waiting for Nav2 action server before sending {label}")
        self.last_wait_log_time = now

    def clear_nav_goal(self):
        self.nav_goal_future = None
        self.nav_goal_handle = None
        self.nav_result_future = None
        self.nav_result_status = None
        self.nav_goal_started_at = None
        self.nav_goal_label = None

    def cancel_nav_goal(self):
        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()
        self.clear_nav_goal()

    def make_pose_stamped(self, pose):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.nav_goal_frame
        msg.pose.position.x = pose.x
        msg.pose.position.y = pose.y
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = math.sin(pose.yaw * 0.5)
        msg.pose.orientation.w = math.cos(pose.yaw * 0.5)
        return msg

    def periodic_log(self, now, desired, distance):
        if now - self.last_log_time < Duration(seconds=self.log_period):
            return
        target_distance = math.hypot(
            self.robot_pose.x - self.target_pose.x,
            self.robot_pose.y - self.target_pose.y,
        )
        yaw_error = self.wrap_angle(desired.yaw - self.robot_pose.yaw)
        phase_error = "n/a"
        if self.perceived_phase is not None:
            phase_error = f"{self.wrap_angle(self.perceived_phase - self.integrated_target_phase):+.3f}"
        visual_error = "n/a"
        if self.visual_bearing_error is not None:
            visual_error = f"{self.visual_bearing_error:+.3f}"
        phase_gate = "ok"
        if (
            self.last_rejected_phase_time is not None
            and now - self.last_rejected_phase_time <= Duration(seconds=self.log_period + 0.2)
        ):
            phase_gate = f"reject:{self.last_rejected_phase_reason}"
        self.get_logger().info(
            f"state={self.state} desired=({desired.x:.2f},{desired.y:.2f}) "
            f"track_error={distance:.2f} yaw_error={yaw_error:+.2f} "
            f"target_distance={target_distance:.2f} "
            f"omega_ref={self.current_target_omega(now):+.3f} "
            f"phase_err={phase_error} visual_err={visual_error} "
            f"phase_gate={phase_gate} "
            f"omega_corr=phase:{self.last_phase_velocity_correction:+.3f},"
            f"visual:{self.last_visual_velocity_correction:+.3f} "
            f"yaw_servo={self.last_visual_yaw_correction:+.3f}"
        )
        self.last_log_time = now

    def angle_to_target(self, x, y):
        return math.atan2(self.target_pose.y - y, self.target_pose.x - x)

    def camera_locked_yaw(self, x, y):
        return self.camera_locked_yaw_to_point(x, y, self.target_pose)

    def docking_ring_pose(self, now):
        if self.should_hold_fixed_observation_pose():
            return self.docking_ring_pose_from_phase(
                self.wrap_angle(self.reconstruction_staging_phase)
            )
        phase = self.predicted_target_phase(now)
        return self.docking_ring_pose_from_phase(phase)

    def docking_ring_pose_from_phase(self, phase):
        return Pose2D(
            self.target_pose.x + self.docking_ring_radius * math.cos(phase),
            self.target_pose.y + self.docking_ring_radius * math.sin(phase),
            phase,
        )

    def camera_locked_yaw_to_point(self, x, y, point):
        yaw = self.wrap_angle(math.atan2(point.y - y, point.x - x) - self.camera_yaw_offset)
        for _ in range(4):
            camera_x, camera_y = self.camera_world_xy(x, y, yaw)
            bearing = math.atan2(point.y - camera_y, point.x - camera_x)
            yaw = self.wrap_angle(bearing - self.camera_yaw_offset)
        return yaw

    def camera_world_xy(self, robot_x, robot_y, robot_yaw):
        cos_yaw = math.cos(robot_yaw)
        sin_yaw = math.sin(robot_yaw)
        return (
            robot_x + cos_yaw * self.camera_offset_x - sin_yaw * self.camera_offset_y,
            robot_y + sin_yaw * self.camera_offset_x + cos_yaw * self.camera_offset_y,
        )

    def robot_xy_from_camera_xy(self, camera_x, camera_y, robot_yaw):
        cos_yaw = math.cos(robot_yaw)
        sin_yaw = math.sin(robot_yaw)
        return (
            camera_x - cos_yaw * self.camera_offset_x + sin_yaw * self.camera_offset_y,
            camera_y - sin_yaw * self.camera_offset_x - cos_yaw * self.camera_offset_y,
        )

    def apply_visual_ring_servo(self, desired_yaw):
        self.last_visual_yaw_correction = 0.0
        if not self.use_visual_servo:
            return desired_yaw
        if self.visual_bearing_error is None or self.last_visual_error_time is None:
            return desired_yaw
        now = self.get_clock().now()
        if now - self.last_visual_error_time > Duration(
            seconds=self.visual_servo_timeout
        ):
            return desired_yaw
        self.last_visual_yaw_correction = (
            self.visual_servo_gain * self.visual_bearing_error
        )
        return self.wrap_angle(
            desired_yaw + self.last_visual_yaw_correction
        )

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    @staticmethod
    def yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def distance_xy(a, b):
        return math.hypot(a.x - b.x, a.y - b.y)

    @staticmethod
    def wrap_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def clamp(value, low, high):
        return max(low, min(high, value))


def main(args=None):
    rclpy.init(args=args)
    node = OrbitMissionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
