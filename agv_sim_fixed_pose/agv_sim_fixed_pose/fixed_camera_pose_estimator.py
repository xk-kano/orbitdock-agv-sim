import math
from dataclasses import dataclass

import numpy as np
import rclpy
from gazebo_msgs.msg import LinkStates
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.optimize import minimize_scalar
from scipy.spatial import cKDTree
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64, Header
from visualization_msgs.msg import Marker, MarkerArray


@dataclass
class PoseYaw:
    x: float
    y: float
    z: float
    yaw: float


class FixedCameraPoseEstimator(Node):
    def __init__(self):
        super().__init__("fixed_camera_pose_estimator")
        self.declare_parameters(
            "",
            [
                ("pointcloud_topic", "/fixed_pose/fixed_depth/points"),
                ("odom_topic", "/agv/odom"),
                ("link_states_topic", "/gazebo/link_states"),
                ("target_link_name", "fixed_pose_target::turntable"),
                ("pose_topic", "/fixed_pose/estimated_target_pose"),
                ("yaw_topic", "/fixed_pose/estimated_yaw"),
                ("confidence_topic", "/fixed_pose/confidence"),
                ("yaw_error_topic", "/fixed_pose/yaw_error"),
                ("marker_topic", "/fixed_pose/pose_markers"),
                ("scene_cloud_topic", "/fixed_pose/scene_crop"),
                ("model_cloud_topic", "/fixed_pose/model_fit"),
                ("visual_error_topic", "/fixed_pose/visual_error"),
                ("use_odom_camera_pose", False),
                ("camera_x", -2.2),
                ("camera_y", 0.0),
                ("camera_z", 0.55),
                ("camera_yaw", 0.0),
                ("camera_offset_x", 0.030),
                ("camera_offset_y", 0.252),
                ("camera_offset_z", 0.170),
                ("camera_yaw_offset", 1.57079632679),
                ("target_angular_velocity", 0.30),
                ("target_x", 0.0),
                ("target_y", 0.0),
                ("target_z", 0.18),
                ("crop_min_x", -0.85),
                ("crop_max_x", 0.85),
                ("crop_min_y", -0.85),
                ("crop_max_y", 0.85),
                ("crop_min_z", 0.03),
                ("crop_max_z", 1.25),
                ("model_voxel", 0.025),
                ("scene_voxel", 0.018),
                ("global_yaw_step", 0.0872664626),
                ("tracking_yaw_window", 0.8),
                ("refine_window", 0.16),
                ("max_match_distance", 0.075),
                ("process_rate_hz", 6.0),
                ("min_scene_points", 120),
                ("max_camera_target_distance", 0.0),
                ("confidence_threshold", 0.35),
                ("publish_debug_clouds", True),
                ("log_period", 1.0),
            ],
        )

        self.use_odom_camera_pose = bool(self.get_parameter("use_odom_camera_pose").value)
        self.camera_pose = PoseYaw(
            float(self.get_parameter("camera_x").value),
            float(self.get_parameter("camera_y").value),
            float(self.get_parameter("camera_z").value),
            float(self.get_parameter("camera_yaw").value),
        )
        self.camera_offset = np.array(
            [
                float(self.get_parameter("camera_offset_x").value),
                float(self.get_parameter("camera_offset_y").value),
                float(self.get_parameter("camera_offset_z").value),
            ],
            dtype=np.float64,
        )
        self.camera_yaw_offset = float(self.get_parameter("camera_yaw_offset").value)
        self.target_pose_hint = PoseYaw(
            float(self.get_parameter("target_x").value),
            float(self.get_parameter("target_y").value),
            float(self.get_parameter("target_z").value),
            0.0,
        )
        self.crop_min = np.array(
            [
                float(self.get_parameter("crop_min_x").value),
                float(self.get_parameter("crop_min_y").value),
                float(self.get_parameter("crop_min_z").value),
            ],
            dtype=np.float64,
        )
        self.crop_max = np.array(
            [
                float(self.get_parameter("crop_max_x").value),
                float(self.get_parameter("crop_max_y").value),
                float(self.get_parameter("crop_max_z").value),
            ],
            dtype=np.float64,
        )
        self.model_voxel = float(self.get_parameter("model_voxel").value)
        self.scene_voxel = float(self.get_parameter("scene_voxel").value)
        self.global_yaw_step = float(self.get_parameter("global_yaw_step").value)
        self.tracking_yaw_window = float(self.get_parameter("tracking_yaw_window").value)
        self.refine_window = float(self.get_parameter("refine_window").value)
        self.max_match_distance = float(self.get_parameter("max_match_distance").value)
        self.process_period = 1.0 / max(0.1, float(self.get_parameter("process_rate_hz").value))
        self.min_scene_points = int(self.get_parameter("min_scene_points").value)
        self.max_camera_target_distance = float(
            self.get_parameter("max_camera_target_distance").value
        )
        self.confidence_threshold = float(self.get_parameter("confidence_threshold").value)
        self.publish_debug_clouds = bool(self.get_parameter("publish_debug_clouds").value)
        self.log_period = float(self.get_parameter("log_period").value)
        self.target_omega = float(self.get_parameter("target_angular_velocity").value)

        pointcloud_topic = self.get_parameter("pointcloud_topic").value
        odom_topic = self.get_parameter("odom_topic").value
        link_states_topic = self.get_parameter("link_states_topic").value

        self.create_subscription(
            PointCloud2, pointcloud_topic, self.on_pointcloud, qos_profile_sensor_data
        )
        if self.use_odom_camera_pose:
            self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
        self.create_subscription(LinkStates, link_states_topic, self.on_link_states, 10)
        self.create_timer(self.process_period, self.process_latest_cloud)

        self.pose_pub = self.create_publisher(
            PoseStamped, self.get_parameter("pose_topic").value, 10
        )
        self.yaw_pub = self.create_publisher(
            Float64, self.get_parameter("yaw_topic").value, 10
        )
        self.confidence_pub = self.create_publisher(
            Float64, self.get_parameter("confidence_topic").value, 10
        )
        self.error_pub = self.create_publisher(
            Float64, self.get_parameter("yaw_error_topic").value, 10
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, self.get_parameter("marker_topic").value, 5
        )
        self.scene_cloud_pub = self.create_publisher(
            PointCloud2, self.get_parameter("scene_cloud_topic").value, 3
        )
        self.model_cloud_pub = self.create_publisher(
            PointCloud2, self.get_parameter("model_cloud_topic").value, 3
        )
        self.visual_error_pub = self.create_publisher(
            Point, self.get_parameter("visual_error_topic").value, 10
        )

        self.link_name = self.get_parameter("target_link_name").value
        self.gt_pose = None
        self.gt_time = None
        self.robot_pose = None
        self.last_estimated_yaw = None
        self.last_confidence = 0.0
        self.latest_cloud_msg = None
        self.last_log_time = self.get_clock().now()
        self.error_samples = []

        self.model_points = self.downsample_points(
            self.build_target_model_points(), self.model_voxel
        )
        self.camera_position = self.current_camera_position()
        self.link_to_optical = self.rotation_optical_from_link()

        self.get_logger().info(
            "Fixed-camera pose estimator ready: "
            f"cloud={pointcloud_topic}, target_link={self.link_name}, "
            f"model_points={self.model_points.shape[0]}, "
            f"use_odom_camera_pose={self.use_odom_camera_pose}"
        )

    def on_odom(self, msg):
        pose = msg.pose.pose
        self.robot_pose = PoseYaw(
            float(pose.position.x),
            float(pose.position.y),
            0.0,
            self.yaw_from_quaternion(pose.orientation),
        )

    def on_link_states(self, msg):
        try:
            index = msg.name.index(self.link_name)
        except ValueError:
            return
        pose = msg.pose[index]
        self.gt_pose = PoseYaw(
            float(pose.position.x),
            float(pose.position.y),
            float(pose.position.z),
            self.yaw_from_quaternion(pose.orientation),
        )
        self.gt_time = self.get_clock().now().nanoseconds * 1e-9

    def on_pointcloud(self, msg):
        self.latest_cloud_msg = msg

    def process_latest_cloud(self):
        msg = self.latest_cloud_msg
        self.latest_cloud_msg = None
        if msg is None:
            return
        now = self.get_clock().now()
        if self.use_odom_camera_pose and self.robot_pose is None:
            self.publish_confidence(0.0)
            self.periodic_log(now, "waiting for AGV odom before CAD pose matching")
            return
        self.camera_position = self.current_camera_position()
        distance_to_target = float(
            np.linalg.norm(
                self.camera_position[:2]
                - np.array([self.target_pose_hint.x, self.target_pose_hint.y])
            )
        )
        if (
            self.max_camera_target_distance > 0.0
            and distance_to_target > self.max_camera_target_distance
        ):
            self.publish_confidence(0.0)
            self.periodic_log(
                now,
                f"waiting for close target view: camera_target_distance={distance_to_target:.2f}m",
            )
            return

        optical = self.pointcloud_to_numpy(msg)
        if optical.shape[0] == 0:
            self.publish_confidence(0.0)
            self.periodic_log(now, "waiting for non-empty fixed camera point cloud")
            return

        world = self.optical_points_to_world(optical)
        scene = self.crop_scene(world)
        if scene.shape[0] < self.min_scene_points:
            self.publish_confidence(0.0)
            self.periodic_log(
                now,
                f"scene crop too small: {scene.shape[0]} points; check camera pose/FOV",
            )
            return
        scene = self.downsample_points(scene, self.scene_voxel)

        result = self.estimate_yaw(scene)
        if result is None:
            self.publish_confidence(0.0)
            self.periodic_log(now, "pose matching failed")
            return

        yaw, confidence, stats, model_visible = result
        self.publish_confidence(confidence)
        if confidence >= self.confidence_threshold:
            self.last_estimated_yaw = yaw
            self.last_confidence = confidence
            self.publish_pose(yaw, confidence, msg.header.stamp)
            if self.publish_debug_clouds:
                self.publish_cloud(scene, "world", msg.header.stamp, self.scene_cloud_pub)
                self.publish_cloud(
                    model_visible, "world", msg.header.stamp, self.model_cloud_pub
                )

        error_text = "gt=n/a"
        gt_yaw = self.ground_truth_yaw_at_stamp(msg.header.stamp)
        if gt_yaw is not None and confidence >= self.confidence_threshold:
            yaw_error = self.wrap_angle(yaw - gt_yaw)
            self.error_samples.append(yaw_error)
            self.error_samples = self.error_samples[-300:]
            self.error_pub.publish(Float64(data=float(yaw_error)))
            rms = math.sqrt(float(np.mean(np.square(self.error_samples))))
            error_text = (
                f"gt={gt_yaw:+.3f} err={yaw_error:+.3f} "
                f"rms={rms:.3f}"
            )

        self.periodic_log(
            now,
            f"pose yaw={yaw:+.3f} confidence={confidence:.2f} "
            f"scene={scene.shape[0]} model_inlier={stats['model_inlier']:.2f} "
            f"scene_inlier={stats['scene_inlier']:.2f} rmse={stats['rmse']:.3f} "
            f"{error_text}",
        )

    def estimate_yaw(self, scene):
        scene_tree = cKDTree(scene)
        if self.last_estimated_yaw is not None and self.last_confidence >= self.confidence_threshold:
            yaws = self.yaw_range(
                self.last_estimated_yaw, self.tracking_yaw_window, self.global_yaw_step
            )
        else:
            yaws = np.arange(-math.pi, math.pi, self.global_yaw_step)

        best = None
        for yaw in yaws:
            candidate = self.evaluate_yaw(float(yaw), scene, scene_tree)
            if candidate is None:
                continue
            if best is None or candidate[1] > best[1]:
                best = candidate
        if best is None:
            return None

        _, _, _, best_yaw = best

        def objective(value):
            candidate = self.evaluate_yaw(float(value), scene, scene_tree)
            if candidate is None:
                return 1e3
            return -candidate[1]

        lower = best_yaw - self.refine_window
        upper = best_yaw + self.refine_window
        refined = minimize_scalar(objective, bounds=(lower, upper), method="bounded")
        final_yaw = float(refined.x) if refined.success else best_yaw
        final = self.evaluate_yaw(final_yaw, scene, scene_tree)
        if final is None:
            final = best

        model_visible, confidence, stats, yaw = final
        return self.wrap_angle(yaw), confidence, stats, model_visible

    def evaluate_yaw(self, yaw, scene, scene_tree):
        model_world = self.target_model_world(yaw)
        visible = self.visible_model_points(model_world)
        if visible.shape[0] < 80:
            return None

        model_distances, _ = scene_tree.query(visible, workers=-1)
        model_tree = cKDTree(visible)
        scene_distances, _ = model_tree.query(scene, workers=-1)

        model_inlier = float(np.count_nonzero(model_distances < self.max_match_distance)) / max(
            1, model_distances.shape[0]
        )
        scene_inlier = float(np.count_nonzero(scene_distances < self.max_match_distance)) / max(
            1, scene_distances.shape[0]
        )
        close = np.concatenate(
            [
                model_distances[model_distances < self.max_match_distance],
                scene_distances[scene_distances < self.max_match_distance],
            ]
        )
        if close.shape[0] == 0:
            rmse = self.max_match_distance
        else:
            rmse = float(np.sqrt(np.mean(np.square(close))))
        rmse_score = max(0.0, 1.0 - rmse / max(0.01, self.max_match_distance))
        confidence = 0.18 * model_inlier + 0.62 * scene_inlier + 0.20 * rmse_score
        stats = {
            "model_inlier": model_inlier,
            "scene_inlier": scene_inlier,
            "rmse": rmse,
        }
        return visible, float(confidence), stats, self.wrap_angle(yaw)

    def visible_model_points(self, model_world):
        rel = model_world - self.camera_position
        distance = np.linalg.norm(rel, axis=1)
        keep = distance > 0.05
        return model_world[keep]

    def target_model_world(self, yaw):
        pose = self.gt_pose if self.gt_pose is not None else self.target_pose_hint
        rotation = self.rotation_z(yaw)
        center = np.array([pose.x, pose.y, pose.z], dtype=np.float64)
        return center + (rotation @ self.model_points.T).T

    def crop_scene(self, world):
        pose = self.gt_pose if self.gt_pose is not None else self.target_pose_hint
        center = np.array([pose.x, pose.y, 0.0], dtype=np.float64)
        local = world - center
        keep = np.all((local >= self.crop_min) & (local <= self.crop_max), axis=1)
        return world[keep]

    def ground_truth_yaw_at_stamp(self, stamp):
        if self.gt_pose is None or self.gt_time is None:
            return None
        stamp_time = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if stamp_time <= 0.0:
            return self.gt_pose.yaw
        dt = stamp_time - self.gt_time
        return self.wrap_angle(self.gt_pose.yaw + self.target_omega * dt)

    def build_target_model_points(self):
        points = []
        self.add_box(points, center=(0.0, 0.0, 0.33), size=(0.90, 0.90, 0.90), step=0.035)
        self.add_cylinder_x(
            points,
            center=(0.515, 0.0, 0.33),
            radius=0.22,
            length=0.12,
            step_angle=64,
            step_length=6,
        )
        self.add_cylinder_x(
            points,
            center=(0.582, 0.0, 0.33),
            radius=0.125,
            length=0.018,
            step_angle=48,
            step_length=2,
        )
        for y, z in ((0.0, 0.492), (0.0, 0.168), (0.162, 0.33), (-0.162, 0.33)):
            self.add_cylinder_x(
                points,
                center=(0.595, y, z),
                radius=0.024,
                length=0.024,
                step_angle=18,
                step_length=2,
            )

        self.add_box(points, center=(0.12, 0.515, 0.37), size=(0.18, 0.13, 0.58), step=0.025)
        self.add_box(points, center=(-0.20, 0.520, 0.58), size=(0.24, 0.12, 0.12), step=0.025)
        self.add_box(points, center=(0.20, -0.515, 0.54), size=(0.22, 0.13, 0.12), step=0.025)
        self.add_box(points, center=(-0.18, -0.515, 0.25), size=(0.30, 0.13, 0.16), step=0.025)
        self.add_box(points, center=(-0.515, 0.12, 0.44), size=(0.13, 0.46, 0.18), step=0.025)
        self.add_box(points, center=(-0.520, -0.22, 0.20), size=(0.12, 0.18, 0.18), step=0.025)
        return np.asarray(points, dtype=np.float64)

    @staticmethod
    def add_box(points, center, size, step):
        cx, cy, cz = center
        sx, sy, sz = size
        axes = [
            (0, sx, sy, sz),
            (1, sy, sx, sz),
            (2, sz, sx, sy),
        ]
        for axis, axis_size, a_size, b_size in axes:
            for sign in (-1.0, 1.0):
                a_values = np.arange(-a_size * 0.5, a_size * 0.5 + step, step)
                b_values = np.arange(-b_size * 0.5, b_size * 0.5 + step, step)
                for a in a_values:
                    for b in b_values:
                        p = [cx, cy, cz]
                        p[axis] += sign * axis_size * 0.5
                        other = [i for i in range(3) if i != axis]
                        p[other[0]] += float(a)
                        p[other[1]] += float(b)
                        points.append(tuple(p))

    @staticmethod
    def add_cylinder_x(points, center, radius, length, step_angle, step_length):
        cx, cy, cz = center
        xs = np.linspace(cx - length * 0.5, cx + length * 0.5, step_length)
        angles = np.linspace(0.0, 2.0 * math.pi, step_angle, endpoint=False)
        for x in xs:
            for angle in angles:
                points.append((float(x), cy + radius * math.cos(angle), cz + radius * math.sin(angle)))

    def optical_points_to_world(self, optical):
        link = optical @ self.link_to_optical.T
        world_rel = link @ self.rotation_z(self.current_camera_yaw()).T
        return world_rel + self.camera_position

    def current_camera_position(self):
        if self.use_odom_camera_pose and self.robot_pose is not None:
            base_xy = np.array([self.robot_pose.x, self.robot_pose.y, 0.0], dtype=np.float64)
            return base_xy + self.rotation_z(self.robot_pose.yaw) @ self.camera_offset
        return np.array(
            [self.camera_pose.x, self.camera_pose.y, self.camera_pose.z], dtype=np.float64
        )

    def current_camera_yaw(self):
        if self.use_odom_camera_pose and self.robot_pose is not None:
            return self.robot_pose.yaw + self.camera_yaw_offset
        return self.camera_pose.yaw

    def world_to_camera_measurement(self, point_world):
        rel_world = np.asarray(point_world, dtype=np.float64) - self.camera_position
        link = self.rotation_z(-self.current_camera_yaw()) @ rel_world
        optical = link @ self.link_to_optical
        forward = float(optical[2])
        lateral = float(optical[0])
        vertical = float(optical[1])
        return forward, lateral, vertical

    @staticmethod
    def pointcloud_to_numpy(msg):
        points = []
        for p in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            x, y, z = float(p[0]), float(p[1]), float(p[2])
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                points.append((x, y, z))
        if not points:
            return np.empty((0, 3), dtype=np.float64)
        return np.asarray(points, dtype=np.float64)

    @staticmethod
    def downsample_points(points, voxel):
        if points.shape[0] == 0 or voxel <= 0.0:
            return points
        keys = np.floor(points / voxel).astype(np.int64)
        _, unique_indices = np.unique(keys, axis=0, return_index=True)
        return points[np.sort(unique_indices)]

    def publish_pose(self, yaw, confidence, stamp):
        pose = self.gt_pose if self.gt_pose is not None else self.target_pose_hint
        ring_center = self.ring_center_world(yaw)
        msg = PoseStamped()
        msg.header.frame_id = "world"
        msg.header.stamp = stamp
        msg.pose.position.x = float(ring_center[0])
        msg.pose.position.y = float(ring_center[1])
        msg.pose.position.z = float(ring_center[2])
        msg.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.orientation.w = math.cos(yaw * 0.5)
        self.pose_pub.publish(msg)
        self.yaw_pub.publish(Float64(data=float(yaw)))
        forward, lateral, vertical = self.world_to_camera_measurement(ring_center)
        bearing = math.atan2(lateral, max(0.01, forward))
        self.visual_error_pub.publish(
            Point(
                x=float(lateral / max(0.01, abs(forward))),
                y=float(vertical / max(0.01, abs(forward))),
                z=float(bearing),
            )
        )
        self.publish_markers(yaw, confidence, stamp)

    def ring_center_world(self, yaw):
        pose = self.gt_pose if self.gt_pose is not None else self.target_pose_hint
        local = np.array([0.582, 0.0, 0.33], dtype=np.float64)
        center = np.array([pose.x, pose.y, pose.z], dtype=np.float64)
        return center + self.rotation_z(yaw) @ local

    def publish_confidence(self, confidence):
        self.confidence_pub.publish(Float64(data=float(confidence)))

    def publish_markers(self, yaw, confidence, stamp):
        markers = MarkerArray()
        pose = self.gt_pose if self.gt_pose is not None else self.target_pose_hint
        center = np.array([pose.x, pose.y, pose.z], dtype=np.float64)

        markers.markers.append(
            self.make_arrow_marker(
                "estimated_yaw",
                0,
                center,
                yaw,
                (0.1, 1.0, 0.3, 1.0),
                stamp,
            )
        )
        if self.gt_pose is not None:
            markers.markers.append(
                self.make_arrow_marker(
                    "ground_truth_yaw",
                    1,
                    center + np.array([0.0, 0.0, 0.08]),
                    self.gt_pose.yaw,
                    (1.0, 0.25, 0.1, 1.0),
                    stamp,
                )
            )
        text = Marker()
        text.header.frame_id = "world"
        text.header.stamp = stamp
        text.ns = "fixed_pose_status"
        text.id = 2
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = float(pose.x)
        text.pose.position.y = float(pose.y)
        text.pose.position.z = float(pose.z + 1.1)
        text.pose.orientation.w = 1.0
        text.scale.z = 0.16
        text.color.r = 0.1
        text.color.g = 1.0
        text.color.b = 0.35
        text.color.a = 1.0
        text.text = f"fixed pose yaw={yaw:+.2f} conf={confidence:.2f}"
        text.lifetime = Duration(seconds=0.5).to_msg()
        markers.markers.append(text)
        self.marker_pub.publish(markers)

    @staticmethod
    def make_arrow_marker(ns, marker_id, center, yaw, rgba, stamp):
        marker = Marker()
        marker.header.frame_id = "world"
        marker.header.stamp = stamp
        marker.ns = ns
        marker.id = marker_id
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        start = center + np.array([0.0, 0.0, 0.45])
        end = start + np.array([0.55 * math.cos(yaw), 0.55 * math.sin(yaw), 0.0])
        marker.points = [
            Point(x=float(start[0]), y=float(start[1]), z=float(start[2])),
            Point(x=float(end[0]), y=float(end[1]), z=float(end[2])),
        ]
        marker.scale.x = 0.035
        marker.scale.y = 0.08
        marker.scale.z = 0.08
        marker.color.r = rgba[0]
        marker.color.g = rgba[1]
        marker.color.b = rgba[2]
        marker.color.a = rgba[3]
        marker.lifetime = Duration(seconds=0.5).to_msg()
        return marker

    @staticmethod
    def publish_cloud(points, frame_id, stamp, publisher):
        if points.shape[0] == 0:
            return
        header = Header()
        header.frame_id = frame_id
        header.stamp = stamp
        cloud = point_cloud2.create_cloud_xyz32(
            header, [(float(p[0]), float(p[1]), float(p[2])) for p in points]
        )
        publisher.publish(cloud)

    def periodic_log(self, now, text):
        if now - self.last_log_time < Duration(seconds=self.log_period):
            return
        self.last_log_time = now
        self.get_logger().info(text)

    @staticmethod
    def yaw_range(center, radius, step):
        values = np.arange(center - radius, center + radius + step, step)
        return np.asarray([FixedCameraPoseEstimator.wrap_angle(v) for v in values])

    @staticmethod
    def yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def wrap_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def rotation_z(yaw):
        c = math.cos(yaw)
        s = math.sin(yaw)
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)

    @staticmethod
    def rotation_optical_from_link():
        return FixedCameraPoseEstimator.rotation_from_rpy(
            -1.57079632679, 0.0, -1.57079632679
        )

    @staticmethod
    def rotation_from_rpy(roll, pitch, yaw):
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
        ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        return rz @ ry @ rx


def main(args=None):
    rclpy.init(args=args)
    node = FixedCameraPoseEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
