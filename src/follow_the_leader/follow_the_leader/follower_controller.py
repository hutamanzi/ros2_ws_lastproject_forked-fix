#!/usr/bin/env python3
"""ROS 2 Jazzy Follower Controller Node for Follow the Leader (TurtleBot3 Burger).

Subscribes to the follower's own LaserScan (/tb3_2/scan), transforms points from
the LiDAR frame into base_link via TF2, detects and tracks the leader cluster,
and publishes velocity commands (/tb3_2/cmd_vel) to maintain desired_distance.
"""

import math
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PointStamped, Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

from follow_the_leader.lidar_tracker import (
    LidarLeaderTracker,
    TrackerConfig,
    compute_p_control,
)


class FollowerController(Node):
    """Autonomous LiDAR-based Follow-the-Leader ROS 2 node."""

    def __init__(self) -> None:
        super().__init__('follower_controller')

        # 1. Declare configurable parameters (simulation + real TurtleBot3 lab)
        self.declare_parameter('desired_distance', 0.60)
        self.declare_parameter('kp_distance', 0.70)
        self.declare_parameter('kp_angle', 1.50)
        self.declare_parameter('max_linear', 0.18)
        self.declare_parameter('max_angular', 0.90)
        self.declare_parameter('min_distance', 0.30)
        self.declare_parameter('scan_timeout', 1.50)
        self.declare_parameter('lost_timeout', 1.50)

        self.declare_parameter('cluster_gap', 0.15)
        self.declare_parameter('min_cluster_points', 2)
        self.declare_parameter('min_cluster_width', 0.02)
        self.declare_parameter('max_cluster_width', 0.40)
        self.declare_parameter('start_angle_deg', 35.0)
        self.declare_parameter('start_min_distance', 0.35)
        self.declare_parameter('start_max_distance', 1.80)
        self.declare_parameter('tracking_distance', 0.45)
        self.declare_parameter('confirmations_required', 2)

        self.declare_parameter('leader_radius', 0.09)
        self.declare_parameter('distance_mode', 'center')  # 'center' | 'surface'
        self.declare_parameter('follow_mode', 'direct')    # 'direct' | 'duck_train'

        self.declare_parameter('start_enabled', True)
        self.declare_parameter('use_twist_stamped', False)
        self.declare_parameter('scan_topic', '/tb3_2/scan')
        self.declare_parameter('cmd_vel_topic', '/tb3_2/cmd_vel')
        self.declare_parameter('base_frame', 'tb3_2/base_link')
        self.declare_parameter('odom_frame', 'tb3_2/odom')
        self.declare_parameter('scan_frame_override', '')

        self.base_frame = str(self.get_parameter('base_frame').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.scan_frame_override = str(self.get_parameter('scan_frame_override').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.use_twist_stamped = bool(self.get_parameter('use_twist_stamped').value)
        self.enabled = bool(self.get_parameter('start_enabled').value)

        self.tracker = LidarLeaderTracker(self._read_tracker_config())

        self.linear = 0.0
        self.angular = 0.0
        self.last_scan_ros_sec: Optional[float] = None
        self.last_msg_stamp_ns: Optional[int] = None
        self.last_status_log_sec: float = -math.inf
        self.diagnostic_times: dict[str, float] = {}
        self.resolved_scan_frame: Optional[str] = None

        # 2. TF2 buffer and listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 3. Publishers (Twist or TwistStamped depending on Gazebo / real TB3 firmware)
        cmd_topic = str(self.get_parameter('cmd_vel_topic').value)
        if self.use_twist_stamped:
            self.cmd_pub = self.create_publisher(TwistStamped, cmd_topic, 10)
        else:
            self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)

        # Optional RViz / validation visualization of the LiDAR-estimated leader
        self.leader_pub = self.create_publisher(
            PointStamped,
            '~/leader_estimate',
            10,
        )

        # 4. LiDAR subscription (SensorData QoS for Gazebo & real LDS-01/LDS-02)
        scan_topic = str(self.get_parameter('scan_topic').value)
        self.scan_sub = self.create_subscription(
            LaserScan,
            scan_topic,
            self.scan_callback,
            qos_profile_sensor_data,
        )

        # 5. Start / Emergency-Stop service
        self.enable_service = self.create_service(
            SetBool,
            '~/enable',
            self.enable_callback,
        )

        # 6. Cyclic 10 Hz control timer on ROS clock (respects use_sim_time)
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info(
            f'FollowerController gestartet | enabled={self.enabled} | '
            f'scan={scan_topic} | cmd_vel={cmd_topic} '
            f'({"TwistStamped" if self.use_twist_stamped else "Twist"}) | '
            f'base_frame={self.base_frame} | mode={self.tracker.cfg.follow_mode} | '
            f'desired_distance={self.tracker.cfg.desired_distance:.2f} m '
            f'({self.tracker.cfg.distance_mode})'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _read_tracker_config(self) -> TrackerConfig:
        return TrackerConfig(
            desired_distance=float(self.get_parameter('desired_distance').value),
            kp_distance=float(self.get_parameter('kp_distance').value),
            kp_angle=float(self.get_parameter('kp_angle').value),
            max_linear=float(self.get_parameter('max_linear').value),
            max_angular=float(self.get_parameter('max_angular').value),
            min_obstacle_distance=float(self.get_parameter('min_distance').value),
            cluster_gap=float(self.get_parameter('cluster_gap').value),
            min_cluster_points=int(self.get_parameter('min_cluster_points').value),
            min_cluster_width=float(self.get_parameter('min_cluster_width').value),
            max_cluster_width=float(self.get_parameter('max_cluster_width').value),
            start_angle_rad=math.radians(float(self.get_parameter('start_angle_deg').value)),
            start_min_distance=float(self.get_parameter('start_min_distance').value),
            start_max_distance=float(self.get_parameter('start_max_distance').value),
            tracking_distance=float(self.get_parameter('tracking_distance').value),
            confirmations_required=int(self.get_parameter('confirmations_required').value),
            lost_timeout_sec=float(self.get_parameter('lost_timeout').value),
            leader_radius=float(self.get_parameter('leader_radius').value),
            distance_mode=str(self.get_parameter('distance_mode').value),
            follow_mode=str(self.get_parameter('follow_mode').value),
        )

    def diagnostic(self, key: str, message: str) -> None:
        now = self._now_sec()
        last = self.diagnostic_times.get(key, -math.inf)
        if now - last >= 2.0:
            self.get_logger().warn(message)
            self.diagnostic_times[key] = now

    def enable_callback(self, request: SetBool.Request, response: SetBool.Response):
        self.enabled = bool(request.data)
        self.tracker.reset()
        self.last_scan_ros_sec = None
        self.last_msg_stamp_ns = None
        self.diagnostic_times.clear()
        self.stop_robot()

        response.success = True
        response.message = 'Follower aktiviert' if self.enabled else 'Follower gestoppt'
        self.get_logger().info(response.message)
        return response

    def publish_velocity(self, v: float, w: float) -> None:
        if self.use_twist_stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.base_frame
            msg.twist.linear.x = float(v)
            msg.twist.angular.z = float(w)
            self.cmd_pub.publish(msg)
        else:
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)
            self.cmd_pub.publish(msg)

    def stop_robot(self) -> None:
        self.linear = 0.0
        self.angular = 0.0
        self.publish_velocity(0.0, 0.0)

    def _candidate_scan_frames(self, raw_frame: str) -> list[str]:
        """Build ordered list of candidate TF2 scan frames for Gazebo & real TB3."""
        candidates: list[str] = []
        if self.scan_frame_override:
            candidates.append(self.scan_frame_override)

        cleaned = raw_frame.lstrip('/')
        if cleaned:
            candidates.append(cleaned)

        # Prefix with robot namespace derived from base_frame (e.g. 'tb3_2/base_link' -> 'tb3_2/')
        ns_prefix = self.base_frame.rsplit('/', 1)[0] + '/' if '/' in self.base_frame else ''

        # Handle Gazebo Harmonic scoped sensor names like 'tb3_2/base_scan/hls_lfcd_lds'
        parts = cleaned.split('/')
        if len(parts) >= 2:
            candidates.append('/'.join(parts[:2]))
            candidates.append(parts[-2])
            if ns_prefix:
                candidates.append(ns_prefix + parts[-2])
        if cleaned == 'base_scan' and ns_prefix:
            candidates.append(ns_prefix + 'base_scan')
        if ns_prefix:
            candidates.append(ns_prefix + 'base_scan')
        candidates.append('base_scan')

        # Deduplicate while preserving priority order
        seen: set[str] = set()
        ordered: list[str] = []
        for frame in candidates:
            if frame and frame not in seen:
                seen.add(frame)
                ordered.append(frame)
        return ordered

    def _lookup_scan_to_base(
        self, raw_frame: str
    ) -> Optional[Tuple[float, float, float, float, float, float]]:
        """Look up static/dynamic TF2 transform from LiDAR frame into base_frame."""
        last_exc: Optional[Exception] = None
        for candidate in self._candidate_scan_frames(raw_frame):
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, candidate, Time())
                if self.resolved_scan_frame != candidate:
                    self.resolved_scan_frame = candidate
                    self.get_logger().info(
                        f'TF2 aufgeloest: {candidate} -> {self.base_frame}'
                    )
                t = tf.transform.translation
                q = tf.transform.rotation
                return (t.x, t.y, q.x, q.y, q.z, q.w)
            except TransformException as exc:
                last_exc = exc

        self.diagnostic(
            'tf_error',
            f'STOPP: TF2-Transformation nach "{self.base_frame}" fehlgeschlagen '
            f'(Scan-Frame="{raw_frame}"): {last_exc}',
        )
        return None

    def _compute_duck_train_velocity(
        self, target_base: Tuple[float, float], leader_distance: float
    ) -> Optional[Tuple[float, float]]:
        """Transform LiDAR leader estimate into follower's own odom frame for Entenzug."""
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException:
            return None

        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        leader_odom = (
            t.x + cos_y * target_base[0] - sin_y * target_base[1],
            t.y + sin_y * target_base[0] + cos_y * target_base[1],
        )
        goal_base = self.tracker.update_duck_train_waypoint(
            leader_odom=leader_odom,
            follower_odom=(t.x, t.y),
            follower_yaw=yaw,
            leader_distance=leader_distance,
        )
        v, w, _, _, _ = compute_p_control(goal_base[0], goal_base[1], self.tracker.cfg)
        return v, w

    def scan_callback(self, msg: LaserScan) -> None:
        if not self.enabled:
            return

        now_sec = self._now_sec()
        if now_sec <= 0.0:
            # Wait for /clock to start when use_sim_time:=true
            return

        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp_ns > 0:
            if self.last_msg_stamp_ns is not None and stamp_ns == self.last_msg_stamp_ns:
                # Ignore duplicate bridged scan without resetting tracker state
                return
            if self.last_msg_stamp_ns is not None and stamp_ns < self.last_msg_stamp_ns:
                # Simulation reset detected — re-sync cleanly
                self.tracker.reset()
                self.get_logger().info('Simulationszeit zurueckgesetzt — Tracker neu gestartet.')

            age = now_sec - (stamp_ns / 1e9)
            if age > self.scan_timeout:
                self.diagnostic(
                    'old_scan',
                    f'STOPP: LiDAR-Daten zu alt (Alter={age:.3f} s > {self.scan_timeout:.2f} s).',
                )
                self.stop_robot()
                return
            self.last_msg_stamp_ns = stamp_ns

        self.last_scan_ros_sec = now_sec

        tf_values = self._lookup_scan_to_base(msg.header.frame_id)
        if tf_values is None:
            self.stop_robot()
            return

        # Refresh dynamic ROS parameters so live tuning with ros2 param set works
        self.tracker.cfg = self._read_tracker_config()

        result = self.tracker.process_scan(
            ranges=msg.ranges,
            angle_min=msg.angle_min,
            angle_increment=msg.angle_increment,
            range_min=msg.range_min,
            range_max=msg.range_max,
            now_sec=now_sec,
            tf_tx=tf_values[0],
            tf_ty=tf_values[1],
            tf_qx=tf_values[2],
            tf_qy=tf_values[3],
            tf_qz=tf_values[4],
            tf_qw=tf_values[5],
        )

        if result.status != 'tracking':
            self.linear = 0.0
            self.angular = 0.0
            if result.status.startswith('stopped_'):
                self.diagnostic(result.status, result.diagnostic)
            self.publish_velocity(0.0, 0.0)
            return

        v = result.linear
        w = result.angular

        # Optional Entenzug (duck-train) extension using only LiDAR observations
        if (
            self.tracker.cfg.follow_mode == 'duck_train'
            and result.center_target is not None
            and result.control_distance is not None
        ):
            duck_cmd = self._compute_duck_train_velocity(
                result.center_target, result.control_distance
            )
            if duck_cmd is not None:
                v, w = duck_cmd
                self.tracker.last_cmd_linear = v
                self.tracker.last_cmd_angular = w

        self.linear = v
        self.angular = w

        # Publish LiDAR leader estimate for RViz2 / Ground-Truth evaluation
        if result.center_target is not None:
            pt = PointStamped()
            pt.header.stamp = msg.header.stamp
            pt.header.frame_id = self.base_frame
            pt.point.x = float(result.center_target[0])
            pt.point.y = float(result.center_target[1])
            pt.point.z = 0.0
            self.leader_pub.publish(pt)

        if now_sec - self.last_status_log_sec >= 1.0:
            self.get_logger().info(result.diagnostic)
            self.last_status_log_sec = now_sec

    def control_loop(self) -> None:
        if not self.enabled:
            self.stop_robot()
            return

        now_sec = self._now_sec()
        if (
            self.last_scan_ros_sec is None
            or (now_sec - self.last_scan_ros_sec) > self.scan_timeout
        ):
            self.diagnostic(
                'scan_timeout',
                f'STOPP: Keine aktuellen LiDAR-Daten (> {self.scan_timeout:.2f} s).',
            )
            self.stop_robot()
            return

        self.publish_velocity(self.linear, self.angular)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FollowerController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
