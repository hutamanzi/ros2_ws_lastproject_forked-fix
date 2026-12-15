"""Pure-Python LiDAR clustering, tracking, and P-control logic for Follow the Leader.

Kept independent of rclpy so the complete perception and control pipeline can be
unit-tested deterministically without requiring a running ROS 2 graph or Gazebo.
"""

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple


Point2D = Tuple[float, float]


@dataclass
class TrackerConfig:
    """Parameters governing LiDAR clustering, target tracking, and P-control."""

    # P-controller parameters
    desired_distance: float = 0.60
    kp_distance: float = 0.70
    kp_angle: float = 1.50
    max_linear: float = 0.18
    max_angular: float = 0.90
    turn_in_place_angle_rad: float = 0.65
    distance_deadzone: float = 0.025
    angle_deadzone: float = 0.035

    # Safety & sensor limits
    min_obstacle_distance: float = 0.30
    min_leader_distance: float = 0.30
    max_leader_distance: float = 2.50

    # Clustering (tuned for TurtleBot3 Burger visible surface: turret + standoffs)
    cluster_gap: float = 0.15
    min_cluster_points: int = 2
    min_cluster_width: float = 0.02
    max_cluster_width: float = 0.40

    # Initial acquisition window (leader starts roughly in front of follower)
    start_angle_rad: float = math.radians(35.0)
    start_min_distance: float = 0.35
    start_max_distance: float = 1.80

    # Tracking & recovery
    tracking_distance: float = 0.45
    ambiguity_margin: float = 0.12
    confirmations_required: int = 2
    lost_timeout_sec: float = 1.5

    # Surface-to-center geometric correction (Section 4 of project spec)
    leader_radius: float = 0.09
    distance_mode: str = 'center'  # 'center' or 'surface'

    # Entenzug (duck-train) waypoint extension parameters
    follow_mode: str = 'direct'  # 'direct' or 'duck_train'
    waypoint_spacing: float = 0.12
    waypoint_reach_radius: float = 0.15
    max_waypoints: int = 250


@dataclass
class ClusterStats:
    """Diagnostic summary for a single extracted LiDAR cluster."""

    points: List[Point2D]
    centroid: Point2D
    width: float
    distance: float
    angle: float
    reason: str  # 'candidate' or rejection tag


@dataclass
class ScanStepResult:
    """Output of processing one LaserScan frame."""

    status: str  # 'acquiring', 'tracking', 'stopped_obstacle', 'stopped_no_leader', 'stopped_multiple'
    linear: float = 0.0
    angular: float = 0.0
    surface_target: Optional[Point2D] = None
    center_target: Optional[Point2D] = None
    surface_distance: Optional[float] = None
    center_distance: Optional[float] = None
    control_distance: Optional[float] = None
    distance_error: Optional[float] = None
    angle_rad: Optional[float] = None
    nearest_point_distance: Optional[float] = None
    cluster_count: int = 0
    candidate_count: int = 0
    confirmations: int = 0
    target_confirmed: bool = False
    diagnostic: str = ''
    clusters: List[ClusterStats] = field(default_factory=list)


def normalize_angle(angle: float) -> float:
    """Wrap angle into [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def predict_target_ego_motion(
    target: Point2D,
    linear_vel: float,
    angular_vel: float,
    dt: float,
) -> Point2D:
    """Predict a base_link target position after follower ego-motion over dt.

    When the follower moves forward by v*dt and rotates by w*dt, a stationary
    point (x, y) in the old base_link frame shifts in the new base_link frame by
    the inverse rigid transform R(-w*dt) * ((x, y) - (v*dt, 0)).
    """
    if dt <= 0.0:
        return target
    dx = target[0] - linear_vel * dt
    dy = target[1]
    dtheta = angular_vel * dt
    cos_t = math.cos(-dtheta)
    sin_t = math.sin(-dtheta)
    return (cos_t * dx - sin_t * dy, sin_t * dx + cos_t * dy)


def apply_center_offset(
    surface_centroid: Point2D,
    leader_radius: float,
    distance_mode: str,
) -> Tuple[Point2D, float, float]:
    """Compute center-corrected target from visible surface centroid.

    Returns (control_target, surface_distance, center_distance).
    """
    sx, sy = surface_centroid
    d_surface = math.hypot(sx, sy)
    if d_surface < 1e-6:
        return surface_centroid, 0.0, 0.0
    d_center = d_surface + max(0.0, leader_radius)
    if distance_mode == 'center' and leader_radius > 0.0:
        scale = d_center / d_surface
        return (sx * scale, sy * scale), d_surface, d_center
    return surface_centroid, d_surface, d_center


def extract_clusters_from_scan(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    tf_tx: float,
    tf_ty: float,
    tf_qx: float,
    tf_qy: float,
    tf_qz: float,
    tf_qw: float,
    cluster_gap: float,
) -> Tuple[List[Point2D], List[List[Point2D]]]:
    """Convert valid LaserScan polar readings to base_link Cartesian clusters."""
    # 2D rotation from quaternion (matches ROS 2 TF2 rotation matrix)
    r11 = 1.0 - 2.0 * (tf_qy * tf_qy + tf_qz * tf_qz)
    r12 = 2.0 * (tf_qx * tf_qy - tf_qz * tf_qw)
    r21 = 2.0 * (tf_qx * tf_qy + tf_qz * tf_qw)
    r22 = 1.0 - 2.0 * (tf_qx * tf_qx + tf_qz * tf_qz)

    all_points: List[Point2D] = []
    clusters: List[List[Point2D]] = []
    current_cluster: List[Point2D] = []

    first_valid = False
    last_valid = False

    for i, r in enumerate(ranges):
        valid = math.isfinite(r) and range_min <= r <= range_max
        if i == 0:
            first_valid = valid
        last_valid = valid

        if not valid:
            if current_cluster:
                clusters.append(current_cluster)
                current_cluster = []
            continue

        theta = angle_min + i * angle_increment
        x = r * math.cos(theta)
        y = r * math.sin(theta)

        xb = r11 * x + r12 * y + tf_tx
        yb = r21 * x + r22 * y + tf_ty
        pt = (xb, yb)
        all_points.append(pt)

        if current_cluster:
            px, py = current_cluster[-1]
            if math.hypot(xb - px, yb - py) > cluster_gap:
                clusters.append(current_cluster)
                current_cluster = []

        current_cluster.append(pt)

    if current_cluster:
        clusters.append(current_cluster)

    # Merge seam cluster on 360-degree scans
    inc = abs(angle_increment)
    full_scan = len(ranges) * inc >= (2.0 * math.pi - 2.0 * inc) if inc > 0.0 else False
    if full_scan and first_valid and last_valid and len(clusters) > 1:
        a = clusters[-1][-1]
        b = clusters[0][0]
        if math.hypot(a[0] - b[0], a[1] - b[1]) <= cluster_gap:
            clusters[0] = clusters[-1] + clusters[0]
            clusters.pop()

    return all_points, clusters


def compute_p_control(
    target_x: float,
    target_y: float,
    cfg: TrackerConfig,
) -> Tuple[float, float, float, float, float]:
    """Compute (v, w, distance, distance_error, alpha) for a relative target."""
    distance = math.hypot(target_x, target_y)
    alpha = math.atan2(target_y, target_x)
    error = distance - cfg.desired_distance

    v = cfg.kp_distance * error
    w = cfg.kp_angle * alpha

    # Clamp speeds (no reversing for safety)
    v = max(0.0, min(cfg.max_linear, v))
    w = max(-cfg.max_angular, min(cfg.max_angular, w))

    # Reduce or stop forward motion when heading error is large
    if abs(alpha) > cfg.turn_in_place_angle_rad:
        v = 0.0
    else:
        v *= math.cos(alpha)

    # Deadzones to avoid jitter around target
    if error < cfg.distance_deadzone:
        v = 0.0
    if abs(alpha) < cfg.angle_deadzone:
        w = 0.0

    return v, w, distance, error, alpha


class LidarLeaderTracker:
    """Stateful LiDAR-based leader detector, tracker, and P-controller."""

    def __init__(self, config: Optional[TrackerConfig] = None):
        self.cfg = config or TrackerConfig()
        self.previous_target: Optional[Point2D] = None
        self.target_confirmed: bool = False
        self.confirmations: int = 0
        self.last_valid_time: Optional[float] = None
        self.last_cmd_linear: float = 0.0
        self.last_cmd_angular: float = 0.0
        self.last_process_time: Optional[float] = None
        self.odom_waypoints: List[Point2D] = []

    def reset(self) -> None:
        """Clear all tracking state and stored duck-train waypoints."""
        self.previous_target = None
        self.target_confirmed = False
        self.confirmations = 0
        self.last_valid_time = None
        self.last_cmd_linear = 0.0
        self.last_cmd_angular = 0.0
        self.last_process_time = None
        self.odom_waypoints.clear()

    def _handle_temporary_loss(self, now_sec: float) -> None:
        """Stop cleanly without permanent deadlock; drop lock after lost_timeout."""
        self.last_cmd_linear = 0.0
        self.last_cmd_angular = 0.0
        if not self.target_confirmed:
            self.confirmations = 0
            self.previous_target = None
            return

        if (
            self.last_valid_time is not None
            and (now_sec - self.last_valid_time) >= self.cfg.lost_timeout_sec
        ):
            # Release stale lock so the follower can cleanly re-acquire
            self.target_confirmed = False
            self.confirmations = 0
            self.previous_target = None
            self.odom_waypoints.clear()

    def update_duck_train_waypoint(
        self,
        leader_odom: Point2D,
        follower_odom: Point2D,
        follower_yaw: float,
        leader_distance: float,
    ) -> Point2D:
        """Append LiDAR-derived leader point in follower's odom frame & pick target.

        Uses strictly the follower's own LiDAR observation transformed into its
        own odom frame (never reads leader odometry or leader TF).
        """
        if not self.odom_waypoints:
            self.odom_waypoints.append(leader_odom)
        else:
            lx, ly = self.odom_waypoints[-1]
            if math.hypot(leader_odom[0] - lx, leader_odom[1] - ly) >= self.cfg.waypoint_spacing:
                self.odom_waypoints.append(leader_odom)
                if len(self.odom_waypoints) > self.cfg.max_waypoints:
                    self.odom_waypoints.pop(0)

        # Pop waypoints already reached by follower (keep at least final leader point)
        while len(self.odom_waypoints) > 1:
            wx, wy = self.odom_waypoints[0]
            if math.hypot(wx - follower_odom[0], wy - follower_odom[1]) <= self.cfg.waypoint_reach_radius:
                self.odom_waypoints.pop(0)
            else:
                break

        # If leader is already near desired distance, aim directly at leader
        if leader_distance <= self.cfg.desired_distance + 0.15 or len(self.odom_waypoints) == 1:
            goal_odom = self.odom_waypoints[-1]
        else:
            goal_odom = self.odom_waypoints[0]

        # Transform odom waypoint back into follower's base_link frame
        dx = goal_odom[0] - follower_odom[0]
        dy = goal_odom[1] - follower_odom[1]
        cos_y = math.cos(-follower_yaw)
        sin_y = math.sin(-follower_yaw)
        return (cos_y * dx - sin_y * dy, sin_y * dx + cos_y * dy)

    def process_scan(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        now_sec: float,
        tf_tx: float = 0.0,
        tf_ty: float = 0.0,
        tf_qx: float = 0.0,
        tf_qy: float = 0.0,
        tf_qz: float = 0.0,
        tf_qw: float = 1.0,
    ) -> ScanStepResult:
        """Process one LaserScan and return safe velocity commands and diagnostics."""
        dt = 0.0
        if self.last_process_time is not None:
            dt = max(0.0, min(1.0, now_sec - self.last_process_time))
        self.last_process_time = now_sec

        all_points, raw_clusters = extract_clusters_from_scan(
            ranges=ranges,
            angle_min=angle_min,
            angle_increment=angle_increment,
            range_min=range_min,
            range_max=range_max,
            tf_tx=tf_tx,
            tf_ty=tf_ty,
            tf_qx=tf_qx,
            tf_qy=tf_qy,
            tf_qz=tf_qz,
            tf_qw=tf_qw,
            cluster_gap=self.cfg.cluster_gap,
        )

        if not all_points:
            self._handle_temporary_loss(now_sec)
            return ScanStepResult(
                status='stopped_no_leader',
                confirmations=self.confirmations,
                target_confirmed=self.target_confirmed,
                diagnostic='STOPP: Keine gueltigen LiDAR-Messpunkte im Scan.',
            )

        nearest = min(math.hypot(x, y) for x, y in all_points)
        if nearest < self.cfg.min_obstacle_distance:
            self.last_cmd_linear = 0.0
            self.last_cmd_angular = 0.0
            return ScanStepResult(
                status='stopped_obstacle',
                nearest_point_distance=nearest,
                cluster_count=len(raw_clusters),
                confirmations=self.confirmations,
                target_confirmed=self.target_confirmed,
                diagnostic=(
                    f'STOPP: Hindernis zu nah! Abstand={nearest:.3f} m '
                    f'(< {self.cfg.min_obstacle_distance:.2f} m).'
                ),
            )

        # Ego-motion prediction of previous_target in the current base_link frame
        predicted_target: Optional[Point2D] = None
        if self.previous_target is not None:
            predicted_target = predict_target_ego_motion(
                self.previous_target,
                self.last_cmd_linear,
                self.last_cmd_angular,
                dt,
            )

        # If lock has already expired before this scan, switch cleanly to re-acquisition
        if (
            self.target_confirmed
            and self.last_valid_time is not None
            and (now_sec - self.last_valid_time) >= self.cfg.lost_timeout_sec
        ):
            self.target_confirmed = False
            self.confirmations = 0
            self.previous_target = None
            predicted_target = None
            self.odom_waypoints.clear()

        candidates: List[Tuple[Point2D, float, float]] = []  # (centroid, score, angle)
        cluster_stats: List[ClusterStats] = []
        rejected = {
            'points': 0,
            'width': 0,
            'distance': 0,
            'angle': 0,
            'tracking': 0,
        }

        for cluster in raw_clusters:
            xs = [p[0] for p in cluster]
            ys = [p[1] for p in cluster]
            width = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
            xc = sum(xs) / len(xs)
            yc = sum(ys) / len(ys)
            distance = math.hypot(xc, yc)
            angle = math.atan2(yc, xc)

            if len(cluster) < self.cfg.min_cluster_points:
                rejected['points'] += 1
                cluster_stats.append(ClusterStats(cluster, (xc, yc), width, distance, angle, 'rejected_points'))
                continue

            if not (self.cfg.min_cluster_width <= width <= self.cfg.max_cluster_width):
                rejected['width'] += 1
                cluster_stats.append(ClusterStats(cluster, (xc, yc), width, distance, angle, 'rejected_width'))
                continue

            if not (self.cfg.min_leader_distance <= distance <= self.cfg.max_leader_distance):
                rejected['distance'] += 1
                cluster_stats.append(ClusterStats(cluster, (xc, yc), width, distance, angle, 'rejected_distance'))
                continue

            if not self.target_confirmed:
                if abs(angle) > self.cfg.start_angle_rad:
                    rejected['angle'] += 1
                    cluster_stats.append(ClusterStats(cluster, (xc, yc), width, distance, angle, 'rejected_angle'))
                    continue
                if not (self.cfg.start_min_distance <= distance <= self.cfg.start_max_distance):
                    rejected['distance'] += 1
                    cluster_stats.append(ClusterStats(cluster, (xc, yc), width, distance, angle, 'rejected_distance'))
                    continue

            if predicted_target is not None:
                delta = math.hypot(xc - predicted_target[0], yc - predicted_target[1])
                if delta > self.cfg.tracking_distance:
                    rejected['tracking'] += 1
                    cluster_stats.append(ClusterStats(cluster, (xc, yc), width, distance, angle, 'rejected_tracking'))
                    continue
                score = delta
            else:
                # During initial acquisition prefer the cluster closest to straight ahead & near desired distance
                score = abs(angle) * 0.8 + abs(distance - self.cfg.desired_distance) * 0.2

            candidates.append(((xc, yc), score, angle))
            cluster_stats.append(ClusterStats(cluster, (xc, yc), width, distance, angle, 'candidate'))

        if not candidates:
            self._handle_temporary_loss(now_sec)
            return ScanStepResult(
                status='stopped_no_leader',
                nearest_point_distance=nearest,
                cluster_count=len(raw_clusters),
                candidate_count=0,
                confirmations=self.confirmations,
                target_confirmed=self.target_confirmed,
                clusters=cluster_stats,
                diagnostic=(
                    f'STOPP: Kein Leader erkannt. Cluster={len(raw_clusters)} | '
                    f'Punkte={rejected["points"]} | Breite={rejected["width"]} | '
                    f'Abstand={rejected["distance"]} | Winkel={rejected["angle"]} | '
                    f'Tracking={rejected["tracking"]}'
                ),
            )

        # Sort candidates by match score; halt if two candidates are ambiguously close
        candidates.sort(key=lambda item: item[1])
        if len(candidates) > 1:
            best_score = candidates[0][1]
            second_score = candidates[1][1]
            if (second_score - best_score) < self.cfg.ambiguity_margin:
                self._handle_temporary_loss(now_sec)
                details = ', '.join(
                    f'd={math.hypot(c[0][0], c[0][1]):.2f}m ({math.degrees(c[2]):.1f}°)'
                    for c in candidates[:3]
                )
                return ScanStepResult(
                    status='stopped_multiple',
                    nearest_point_distance=nearest,
                    cluster_count=len(raw_clusters),
                    candidate_count=len(candidates),
                    confirmations=self.confirmations,
                    target_confirmed=self.target_confirmed,
                    clusters=cluster_stats,
                    diagnostic=f'STOPP: Mehrdeutige Leader-Kandidaten ({len(candidates)}): {details}',
                )

        surface_target = candidates[0][0]
        self.previous_target = surface_target
        self.last_valid_time = now_sec
        self.confirmations += 1

        control_target, d_surface, d_center = apply_center_offset(
            surface_target,
            self.cfg.leader_radius,
            self.cfg.distance_mode,
        )

        if self.confirmations < self.cfg.confirmations_required:
            self.last_cmd_linear = 0.0
            self.last_cmd_angular = 0.0
            return ScanStepResult(
                status='acquiring',
                surface_target=surface_target,
                center_target=control_target,
                surface_distance=d_surface,
                center_distance=d_center,
                control_distance=math.hypot(control_target[0], control_target[1]),
                angle_rad=math.atan2(control_target[1], control_target[0]),
                nearest_point_distance=nearest,
                cluster_count=len(raw_clusters),
                candidate_count=len(candidates),
                confirmations=self.confirmations,
                target_confirmed=False,
                clusters=cluster_stats,
                diagnostic=(
                    f'Leader-Bestaetigung ({self.confirmations}/'
                    f'{self.cfg.confirmations_required})...'
                ),
            )

        newly_confirmed = not self.target_confirmed
        self.target_confirmed = True

        v, w, ctrl_dist, error, alpha = compute_p_control(
            control_target[0], control_target[1], self.cfg
        )
        self.last_cmd_linear = v
        self.last_cmd_angular = w

        prefix = 'Leader erfasst - Tracking aktiv | ' if newly_confirmed else ''
        return ScanStepResult(
            status='tracking',
            linear=v,
            angular=w,
            surface_target=surface_target,
            center_target=control_target,
            surface_distance=d_surface,
            center_distance=d_center,
            control_distance=ctrl_dist,
            distance_error=error,
            angle_rad=alpha,
            nearest_point_distance=nearest,
            cluster_count=len(raw_clusters),
            candidate_count=len(candidates),
            confirmations=self.confirmations,
            target_confirmed=True,
            clusters=cluster_stats,
            diagnostic=(
                f'{prefix}d_ctrl={ctrl_dist:.3f} m (surf={d_surface:.3f} m) | '
                f'soll={self.cfg.desired_distance:.2f} m | err={error:+.3f} m | '
                f'alpha={math.degrees(alpha):+.1f}° | v={v:.3f} | w={w:.3f}'
            ),
        )
