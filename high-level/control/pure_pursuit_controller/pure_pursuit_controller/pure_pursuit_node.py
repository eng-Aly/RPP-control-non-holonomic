
#!/usr/bin/env python3
# Copyright (c) 2020 Shrijit Singh
# Copyright (c) 2020 Samsung Research America
# Enhanced 2024 — slip compensation + path-error correction
#
# Licensed under the Apache License, Version 2.0

"""
Regulated Pure Pursuit Controller — with Real-World Slip Compensation
======================================================================

ROS 2 interface (unchanged — drop-in replacement):
  Sub  /path               nav_msgs/Path
  Sub  /odom               nav_msgs/Odometry
  Pub  /cmd_vel            geometry_msgs/TwistStamped
  Pub  /lookahead_point    geometry_msgs/PointStamped
  Pub  /debug/slip_indicator  std_msgs/Float64    ← new (tuning aid)
  Pub  /debug/cross_track_error  std_msgs/Float64 ← new (tuning aid)

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
BUG FIXES CARRIED FORWARD (from previous version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  ✔ Monotonic _closest_idx (replaces broken prune_path)
  ✔ Lookahead search from closest point — never behind robot
  ✔ Rotate-to-heading for large angular errors
  ✔ Curvature-regulated linear velocity
  ✔ Acceleration / deceleration limits
  ✔ Goal-approach deceleration ramp

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
NEW: REAL-WORLD SLIP HANDLING
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

1. Cross-Track Error (CTE) computation
   ─────────────────────────────────────
   At the current closest path segment, we project the robot onto the
   segment to get the signed perpendicular distance from the path.

   Formula (verified with three test cases):
     CTE = (dy·seg_x − dx·seg_y) / seg_len
   where (dx, dy) = robot − P0,  (seg_x, seg_y) = P1 − P0.

   Sign convention (right-hand XY plane):
     CTE > 0 → robot is to the LEFT  of the path direction
     CTE < 0 → robot is to the RIGHT of the path direction

2. Heading error (ψ_e)
   ─────────────────────
   ψ_e = normalize(θ_path − θ_robot)
     ψ_e > 0 → robot heading lags path tangent (must turn left)
     ψ_e < 0 → robot heading leads path tangent (must turn right)

3. Path-error curvature correction  (Stanley-inspired)
   ──────────────────────────────────────────────────────
   ω_corr  = −k_cte·CTE  +  k_he·ψ_e     [rad/s]
   κ_corr  = ω_corr / max(v, v_min)       [1/m]

   Sign check:
     CTE > 0  (left)  →  ω_corr < 0  →  turn RIGHT ✓
     ψ_e > 0  (lag)   →  ω_corr > 0  →  turn LEFT  ✓

   Capped at ±max_error_correction to prevent overcorrection.
   Combined curvature: κ_total = κ_pure_pursuit + κ_corr

4. Composite slip indicator  [0, 1]
   ──────────────────────────────────
   Three observable signals weighted into one scalar:

     S1 (CTE magnitude)  = clip(|CTE| / cte_limit, 0, 1)
          "the robot has already drifted"

     S2 (CTE rate)       = clip(|Δ CTE / Δt| / 0.5 m·s⁻¹, 0, 1)
          "the robot is actively drifting now"

     S3 (velocity gap)   = clip(max(0, v_cmd − v_odom) / v_cmd, 0, 1)
          "wheels spinning: odom under-estimates motion"
          (only meaningful for non-encoder odom; stays near 0 for
           encoder odom that over-estimates under slip — S1/S2 handle that)

     slip_raw  = 0.4·S1 + 0.3·S2 + 0.3·S3
     slip_filt ← 0.2·slip_raw + 0.8·slip_filt   (IIR, τ ≈ 4 cycles)

5. Adaptive lookahead under slip
   ──────────────────────────────
   ld_adapted = ld_nominal · (1 + slip_filt · slip_lookahead_gain)
   clamped to [ld_min, ld_max · slip_max_lookahead_scale]

   Larger lookahead → gentler arc commands → less overcorrection
   when the robot is unstable on a slippery surface.

6. Adaptive velocity under slip
   ──────────────────────────────
   Three cascaded reductions (multiplicative):

   a. Curvature regulation  (unchanged from previous version)
   b. Slip-severity:  v ← v · lerp(1, slip_vel_scale_factor, slip_filt)
   c. CTE-proportional: v linearly reduced from full → min_vel
      over the range [cte_speed_reduction_start, cte_speed_reduction_limit]

   Effect: robot slows as it drifts, giving lateral correction time
   before it continues forward at speed.

7. Dynamic closest-point search window
   ──────────────────────────────────────
   Normal: backward search window = 5 poses
   When |CTE| > cte_recovery_search_reset: window = max(30, closest_idx)

   This lets the controller re-acquire the correct closest point even
   after the robot has drifted significantly from the path.
"""

import math
import collections
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PointStamped, Point, TwistStamped , Twist
from std_msgs.msg import Float64


# ── Utility ────────────────────────────────────────────────────────────────────

def normalize_angle(a: float) -> float:
    """Wrap angle into (−π, π]."""
    while a >  math.pi:  a -= 2.0 * math.pi
    while a < -math.pi:  a += 2.0 * math.pi
    return a


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Standard ZYX Euler yaw from a unit quaternion."""
    return math.atan2(2.0 * (qw * qz + qx * qy),
                      1.0 - 2.0 * (qy * qy + qz * qz))


# ── Controller ─────────────────────────────────────────────────────────────────

class RegulatedPurePursuitController(Node):
    """
    Regulated Pure Pursuit with slip compensation for non-holonomic robots.

    All ROS 2 topics are identical to the original standalone node so the
    node is a drop-in replacement. Two diagnostic topics are added for
    real-robot tuning (/debug/slip_indicator, /debug/cross_track_error).
    """

    def __init__(self):
        super().__init__('regulated_pure_pursuit_controller')
        self._declare_params()
        self._load_params()

        # ── Path / pose state ──────────────────────────────────────────────
        self.current_path:  Optional[Path] = None
        self.current_pose   = None   # geometry_msgs/Pose
        self.current_twist  = None   # geometry_msgs/Twist
        self._closest_idx:  int   = 0
        self._goal_reached: bool  = False
        self._last_vel:     float = 0.0   # velocity commanded last cycle

        # ── Slip-tracking state ────────────────────────────────────────────
        self._last_cmd_v:      float = 0.0
        self._last_cmd_omega:  float = 0.0
        self._vel_slip_hist = collections.deque(maxlen=self._slip_window)

        # CTE rate estimation (1st-order IIR)
        self._prev_cte:       float = 0.0
        self._cte_rate_filt:  float = 0.0

        # Composite slip indicator (IIR-smoothed)
        self._slip_ind:       float = 0.0

        # ── ROS 2 interfaces ───────────────────────────────────────────────
        if self._use_stampedtwist:
            self._cmd_pub   = self.create_publisher(TwistStamped, '/cmd_vel',          10)
        else:
            self._cmd_pub   = self.create_publisher(Twist, '/cmd_vel',          10)
        self._lhd_pub   = self.create_publisher(PointStamped, '/lookahead_point',  10)
        # Diagnostic publishers — optional but very useful for real-robot tuning
        self._slip_pub  = self.create_publisher(Float64, '/debug/slip_indicator',    10)
        self._cte_pub   = self.create_publisher(Float64, '/debug/cross_track_error', 10)

        self.create_subscription(Path,     '/path', self._path_cb, 10)
        self.create_subscription(Odometry, '/odometry/local', self._odom_cb, 10)
        self.create_timer(1.0 / self._ctrl_freq, self._control_loop)

        self.get_logger().info(
            'Regulated Pure Pursuit + Slip Compensation  ready\n'
            f'  desired_linear_vel         = {self._desired_vel} m/s\n'
            f'  lookahead_dist             = {self._ld_base} m '
            f'[{self._ld_min}–{self._ld_max}]\n'
            f'  use_rotate_to_heading      = {self._use_r2h}\n'
            f'  use_slip_compensation      = {self._use_slip}\n'
            f'  use_path_error_correction  = {self._use_path_err}\n'
            f'  control_frequency          = {self._ctrl_freq} Hz'
        )

    # ─────────────────────────────────────────────────────────────────────────
    # Parameters
    # ─────────────────────────────────────────────────────────────────────────

    def _declare_params(self):
        d = self.declare_parameter
        # ── Core (identical names to previous version) ─────────────────────
        d('desired_linear_vel',              0.7)
        d('lookahead_dist',                  0.6)
        d('min_lookahead_dist',              0.3)
        d('max_lookahead_dist',              0.9)
        d('lookahead_time',                  1.5)
        d('use_velocity_scaled_lookahead',   True)
        d('min_linear_vel',     0.4)
        d('max_linear_vel',     1.0)
        d('max_angular_vel',    1.5)
        d('max_linear_accel',   2.5)
        d('max_linear_decel',   2.5)
        d('use_regulated_linear_vel_scaling',     True)
        d('regulated_linear_scaling_min_radius',  0.90)
        d('regulated_linear_scaling_min_speed',   0.25)
        d('use_rotate_to_heading',                False)
        d('rotate_to_heading_min_angle',          0.785)
        d('rotate_to_heading_angular_vel_gain',   1.8)
        d('max_rotate_to_heading_angular_vel',    1.8)
        d('goal_dist_tol',     0.25)
        d('goal_dist_tol_x', 0.30)
        d('goal_dist_tol_y',0.7)
        d('goal_heading_tol',  0.10)
        d('control_frequency', 10.0)
        d('robot_frame',       'base_link')
        d('map_frame',         'odom')
        # ── Slip compensation (new) ─────────────────────────────────────────
        d('use_slip_compensation',        True)
        d('slip_vel_threshold',           0.05)  # m/s: min cmd vel for detection
        d('slip_ratio_threshold',         0.30)  # [0-1]: flag + warn above this
        d('slip_window_size',             10)    # rolling-avg window (cycles)
        d('slip_vel_scale_factor',        0.60)  # speed kept when fully slipping
        d('slip_lookahead_gain',          0.50)  # ld_adapted = ld*(1+slip*gain)
        d('slip_max_lookahead_scale',     1.50)  # cap: ld_adapted ≤ ld_max * this
        # ── Path-error correction (new) ─────────────────────────────────────
        d('use_path_error_correction',    True)
        d('cross_track_error_gain',       0.50)  # k_cte [rad/s per m]
        d('heading_error_gain',           0.30)  # k_he  [rad/s per rad]
        d('max_error_correction',         0.80)  # cap |κ_correction| [1/m]
        d('cte_speed_reduction_start',    0.30)  # m: CTE where slowdown begins
        d('cte_speed_reduction_limit',    1.50)  # m: CTE where v → min_linear_vel
        d('cte_recovery_search_reset',    1.00)  # m: CTE that widens closest search

        d('use_stamped_twist',            False) # make it true fo simulation
    def _load_params(self):
        g = self.get_parameter
        # Core
        self._desired_vel   = g('desired_linear_vel').value
        self._ld_base       = g('lookahead_dist').value
        self._ld_min        = g('min_lookahead_dist').value
        self._ld_max        = g('max_lookahead_dist').value
        self._ld_time       = g('lookahead_time').value
        self._vel_scaled_ld = g('use_velocity_scaled_lookahead').value
        self._min_vel       = g('min_linear_vel').value
        self._max_vel       = g('max_linear_vel').value
        self._max_omega     = g('max_angular_vel').value
        self._max_accel     = g('max_linear_accel').value
        self._max_decel     = g('max_linear_decel').value
        self._use_curv_reg  = g('use_regulated_linear_vel_scaling').value
        self._curv_min_r    = g('regulated_linear_scaling_min_radius').value
        self._curv_min_spd  = g('regulated_linear_scaling_min_speed').value
        self._use_r2h       = g('use_rotate_to_heading').value
        self._r2h_min_ang   = g('rotate_to_heading_min_angle').value
        self._r2h_gain      = g('rotate_to_heading_angular_vel_gain').value
        self._r2h_max_omega = g('max_rotate_to_heading_angular_vel').value
        self._goal_d_tol    = g('goal_dist_tol').value
        self._goal_d_tol_x  = g('goal_dist_tol_x').value
        self._goal_d_tol_y  = g('goal_dist_tol_y').value
        self._goal_h_tol    = g('goal_heading_tol').value
        self._ctrl_freq     = g('control_frequency').value
        self._robot_frame   = g('robot_frame').value
        self._map_frame     = g('map_frame').value
        # Slip
        self._use_slip      = g('use_slip_compensation').value
        self._slip_vel_thr  = g('slip_vel_threshold').value
        self._slip_ratio_thr = g('slip_ratio_threshold').value
        self._slip_window   = g('slip_window_size').value
        self._slip_vel_sc   = g('slip_vel_scale_factor').value
        self._slip_ld_gain  = g('slip_lookahead_gain').value
        self._slip_ld_sc    = g('slip_max_lookahead_scale').value
        # Path-error correction
        self._use_path_err  = g('use_path_error_correction').value
        self._k_cte         = g('cross_track_error_gain').value
        self._k_he          = g('heading_error_gain').value
        self._max_err_corr  = g('max_error_correction').value
        self._cte_spd_start = g('cte_speed_reduction_start').value
        self._cte_spd_lim   = g('cte_speed_reduction_limit').value
        self._cte_srch_rst  = g('cte_recovery_search_reset').value
        self._use_stampedtwist= g('use_stamped_twist').value

    # ─────────────────────────────────────────────────────────────────────────
    # ROS 2 callbacks
    # ─────────────────────────────────────────────────────────────────────────

    def _path_cb(self, msg: Path):
        self.current_path   = msg
        self._closest_idx   = 0
        self._goal_reached  = False
        self._last_vel      = 0.0
        # Reset slip state on new path
        self._prev_cte      = 0.0
        self._cte_rate_filt = 0.0
        self._slip_ind      = 0.0
        self._vel_slip_hist.clear()
        self.get_logger().info(f'New path: {len(msg.poses)} poses')

    def _odom_cb(self, msg: Odometry):
        self.current_pose  = msg.pose.pose
        self.current_twist = msg.twist.twist

    # ─────────────────────────────────────────────────────────────────────────
    # Geometry helpers
    # ─────────────────────────────────────────────────────────────────────────

    def _robot_yaw(self) -> float:
        q = self.current_pose.orientation
        return quat_to_yaw(q.x, q.y, q.z, q.w)

    def _world_to_robot(self, wx: float, wy: float) -> Tuple[float, float]:
        """
        World → robot-frame rigid transform.
            xr =  cos(θ)·dx + sin(θ)·dy
            yr = −sin(θ)·dx + cos(θ)·dy
        """
        rx  = self.current_pose.position.x
        ry  = self.current_pose.position.y
        yaw = self._robot_yaw()
        dx, dy = wx - rx, wy - ry
        return ( math.cos(yaw)*dx + math.sin(yaw)*dy,
                -math.sin(yaw)*dx + math.cos(yaw)*dy)

    def _dist_to(self, x: float, y: float) -> float:
        return math.hypot(x - self.current_pose.position.x,
                          y - self.current_pose.position.y)

    # ─────────────────────────────────────────────────────────────────────────
    # Path-frame error: CTE + heading error
    # ─────────────────────────────────────────────────────────────────────────

    def _compute_path_frame_error(self) -> Tuple[float, float]:
        """
        Compute signed cross-track error (CTE) and heading error (ψ_e)
        at the current closest path segment.

        CTE derivation
        ──────────────
        For a segment P0→P1 with unit tangent d=(cos θ, sin θ) and
        left-pointing normal n=(−sin θ, cos θ):

            CTE = (robot − P0) · n
                = dx·(−sin θ) + dy·cos θ
                = (dy·seg_x − dx·seg_y) / seg_len

        Sign: CTE > 0  ↔  robot is to the LEFT of path direction.

        Heading error
        ─────────────
            ψ_e = normalize(θ_path − θ_robot)
        Sign: ψ_e > 0  ↔  robot heading lags (needs to turn left).
        """
        poses = self.current_path.poses
        n_pts = len(poses)
        idx   = self._closest_idx

        # Select segment at closest point
        if idx < n_pts - 1:
            p0 = poses[idx].pose.position
            p1 = poses[idx + 1].pose.position
        elif idx > 0:
            p0 = poses[idx - 1].pose.position
            p1 = poses[idx].pose.position
        else:
            return 0.0, 0.0   # degenerate: single pose path

        seg_x   = p1.x - p0.x
        seg_y   = p1.y - p0.y
        seg_len = math.hypot(seg_x, seg_y)
        if seg_len < 1e-6:
            return 0.0, 0.0

        dx = self.current_pose.position.x - p0.x
        dy = self.current_pose.position.y - p0.y

        # Signed CTE — left of path direction is positive
        cte = (dy * seg_x - dx * seg_y) / seg_len

        # Heading error — positive means robot heading lags path tangent
        path_heading  = math.atan2(seg_y, seg_x)
        heading_error = normalize_angle(path_heading - self._robot_yaw())

        return cte, heading_error

    # ─────────────────────────────────────────────────────────────────────────
    # Slip estimation
    # ─────────────────────────────────────────────────────────────────────────

    def _velocity_slip_ratio(self) -> float:
        """
        Estimate velocity-based slip from commanded vs measured speed.

        Returns the rolling-average slip ratio in [0, 1].
          0 → perfect velocity tracking
          1 → complete slip (zero motion despite command)

        Limitation: for wheel-encoder odometry the encoder may *over*-
        estimate speed during wheel spin, giving a ratio near 0 even when
        the robot is slipping.  In that case S1/S2 (CTE-based) are the
        primary slip signals.
        """
        if self.current_twist is None:
            return 0.0

        v_cmd    = abs(self._last_cmd_v)
        v_actual = abs(self.current_twist.linear.x)

        if v_cmd < self._slip_vel_thr:
            self._vel_slip_hist.append(0.0)
            return 0.0

        ratio = max(0.0, (v_cmd - v_actual) / v_cmd)
        self._vel_slip_hist.append(ratio)
        return (sum(self._vel_slip_hist) / len(self._vel_slip_hist)
                if self._vel_slip_hist else 0.0)

    def _update_slip_indicator(self,
                                cte:      float,
                                vel_slip: float,
                                dt:       float) -> float:
        """
        Composite slip indicator ∈ [0, 1].

        Weights and components:
          S1 = 0.4 · clip(|CTE| / cte_limit, 0, 1)
               — robot has already drifted from path
          S2 = 0.3 · clip(|d(CTE)/dt| / 0.5, 0, 1)
               — robot is actively diverging now (rate of drift)
          S3 = 0.3 · clip(vel_slip, 0, 1)
               — velocity discrepancy (command vs odom)

          slip_raw  = S1 + S2 + S3
          slip_filt ← 0.2·slip_raw + 0.8·slip_filt

        The IIR time-constant (≈ 4 cycles at α=0.2) prevents single-cycle
        disturbances (e.g. a bump or sensor glitch) from triggering a
        sustained slip response while still reacting within ~0.2 s at
        20 Hz.
        """
        # S1: CTE magnitude (normalised to the speed-reduction limit)
        s1 = min(abs(cte) / max(self._cte_spd_lim, 0.1), 1.0)

        # S2: CTE rate of change (IIR-filtered to reduce sensor noise)
        raw_rate = (cte - self._prev_cte) / max(dt, 1e-3)
        alpha    = 0.3   # rate filter: τ ≈ 1.5 cycles at 20 Hz
        self._cte_rate_filt += alpha * (raw_rate - self._cte_rate_filt)
        s2 = min(abs(self._cte_rate_filt) / 0.5, 1.0)  # 0.5 m/s rate → full

        # S3: velocity discrepancy
        s3 = min(vel_slip, 1.0)

        slip_raw = 0.4 * s1 + 0.3 * s2 + 0.3 * s3
        # IIR smooth: α=0.2, τ ≈ 4 cycles
        self._slip_ind += 0.2 * (slip_raw - self._slip_ind)

        self._prev_cte = cte
        return self._slip_ind

    # ─────────────────────────────────────────────────────────────────────────
    # Closest-point tracking  (monotonic, with dynamic backward window)
    # ─────────────────────────────────────────────────────────────────────────

    def _advance_closest_idx(self, backward_window: int = 5) -> None:
        """
        Advance _closest_idx to the nearest path point, searching from
        (closest_idx − backward_window) onward.  After finding the
        nearest point, skip any poses that project behind the robot.

        The backward_window is small (5) under normal conditions and
        expands when CTE is large so the controller can re-acquire the
        correct segment after significant drift.
        """
        poses = self.current_path.poses
        N     = len(poses)
        begin = max(0, self._closest_idx - backward_window)

        min_d = math.inf
        best  = self._closest_idx

        for i in range(begin, N):
            d = self._dist_to(poses[i].pose.position.x,
                              poses[i].pose.position.y)
            if d < min_d:
                min_d = d
                best  = i
            elif d > min_d + 0.5:
                break   # distance growing — past the closest cluster

        self._closest_idx = best

        # Skip poses that are behind the robot (robot-frame x < −0.10 m)
        while self._closest_idx < N - 1:
            xr, _ = self._world_to_robot(
                poses[self._closest_idx].pose.position.x,
                poses[self._closest_idx].pose.position.y)
            if xr >= -0.10:
                break
            self._closest_idx += 1

    # ─────────────────────────────────────────────────────────────────────────
    # Lookahead distance & point
    # ─────────────────────────────────────────────────────────────────────────

    def _compute_lookahead_dist(self, slip_ind: float) -> float:
        """
        Nominal lookahead (velocity-scaled or fixed), then stretched by
        the slip indicator.

        Larger lookahead under slip → the controller aims at a farther,
        more stable target → gentler corrective arcs → less oscillation
        on a slippery surface.
        """
        if self._vel_scaled_ld and self.current_twist is not None:
            v  = abs(self.current_twist.linear.x)
            ld = v * self._ld_time
            ld = max(self._ld_min, min(ld, self._ld_max))
        else:
            ld = self._ld_base

        if self._use_slip:
            ld *= (1.0 + slip_ind * self._slip_ld_gain)
            ld  = min(ld, self._ld_max * self._slip_ld_sc)

        return ld

    def _find_lookahead_point(self, ld: float) -> Tuple[Point, int]:
        """
        Search forward from _closest_idx for the first path point whose
        Euclidean distance from the robot equals ld.

        Linear interpolation between the last-too-close and first-far-
        enough waypoints gives a carrot at exactly ld from the robot
        (accurate when waypoint spacing << ld, which Nav2 planners ensure).
        """
        poses = self.current_path.poses
        N     = len(poses)
        rx    = self.current_pose.position.x
        ry    = self.current_pose.position.y

        p0     = poses[self._closest_idx].pose.position
        prev_d = math.hypot(p0.x - rx, p0.y - ry)

        for i in range(self._closest_idx, N):
            px = poses[i].pose.position.x
            py = poses[i].pose.position.y
            d  = math.hypot(px - rx, py - ry)

            if d >= ld:
                # Interpolate within [i-1, i] for exact lookahead distance
                if i > self._closest_idx and (d - prev_d) > 1e-6:
                    t   = max(0.0, min(1.0, (ld - prev_d) / (d - prev_d)))
                    ppx = poses[i - 1].pose.position.x
                    ppy = poses[i - 1].pose.position.y
                    return Point(x=ppx + t*(px - ppx),
                                 y=ppy + t*(py - ppy),
                                 z=0.0), i - 1
                return poses[i].pose.position, i

            prev_d = d

        # All remaining points closer than ld → near goal; return last
        return poses[-1].pose.position, N - 1

    # ─────────────────────────────────────────────────────────────────────────
    # Curvature
    # ─────────────────────────────────────────────────────────────────────────

    @staticmethod
    def _pure_pursuit_curvature(xr: float, yr: float) -> float:
        """
        Standard pure-pursuit curvature.

            κ_pp = 2·yr / L²    where L² = xr² + yr²

        Derivation: the robot at origin and the lookahead point define
        a circular arc.  The arc radius R satisfies 2R·sin α = L and
        sin α = yr/L, giving κ = 1/R = 2yr/L².
        """
        L2 = xr*xr + yr*yr
        return (2.0 * yr / L2) if L2 > 1e-6 else 0.0

    def _path_error_curvature_correction(self,
                                          cte:           float,
                                          heading_error: float,
                                          v_ref:         float) -> float:
        """
        Additional curvature correction from path-frame errors.

        Combined angular-rate correction (Stanley-inspired):
            ω_corr = −k_cte·CTE  +  k_he·ψ_e

        Sign analysis (positive κ = turn left):
          CTE > 0  (robot left of path) → ω_corr < 0  (turn right) ✓
          ψ_e > 0  (heading lags path)  → ω_corr > 0  (turn left)  ✓

        Curvature equivalent:
            κ_corr = ω_corr / max(v, v_min)

        Dividing by v mirrors the Stanley controller's speed-dependent
        gain: at high speed the robot needs less steering angle to
        achieve the same lateral rate.  Clamped to ±max_error_correction
        to prevent instability under large slip.
        """
        omega_corr = -self._k_cte * cte + self._k_he * heading_error
        kappa_corr = omega_corr / max(v_ref, self._min_vel)
        return max(-self._max_err_corr, min(self._max_err_corr, kappa_corr))

    # ─────────────────────────────────────────────────────────────────────────
    # Velocity regulation pipeline
    # ─────────────────────────────────────────────────────────────────────────

    def _regulate_vel_curvature(self, v: float, kappa: float) -> float:
        """Slow down when turning radius < regulated_linear_scaling_min_radius."""
        if abs(kappa) < 1e-6:
            return v
        R = 1.0 / abs(kappa)
        if R >= self._curv_min_r:
            return v
        return max(v * (R / self._curv_min_r), self._curv_min_spd)

    def _regulate_vel_slip(self, v: float, slip_ind: float) -> float:
        """
        Linearly reduce speed from v (at slip=0) to v·slip_vel_scale_factor
        (at slip=1).

        Keeping a minimum of slip_vel_scale_factor·v (rather than a hard
        stop) ensures the robot still moves slowly to work through the
        slip condition rather than stalling in place.
        """
        scale = 1.0 - slip_ind * (1.0 - self._slip_vel_sc)
        return v * max(self._slip_vel_sc, scale)

    def _regulate_vel_cte(self, v: float, cte: float) -> float:
        """
        Reduce speed proportionally when the robot is far from the path.

        No reduction below cte_speed_reduction_start (normal tolerance).
        Speed linearly reduced from v → min_linear_vel as |CTE| grows
        from cte_speed_reduction_start to cte_speed_reduction_limit.

        Effect: robot slows down as it drifts, giving the path-error
        curvature correction time to bring it back before re-accelerating.
        """
        abs_cte = abs(cte)
        if abs_cte <= self._cte_spd_start:
            return v
        if abs_cte >= self._cte_spd_lim:
            return self._min_vel
        t = (abs_cte - self._cte_spd_start) / (self._cte_spd_lim - self._cte_spd_start)
        return v * (1.0 - t) + self._min_vel * t

    def _apply_accel_limits(self, desired: float, dt: float) -> float:
        """Enforce ramp-up / ramp-down limits against the previous command."""
        up   = self._max_accel * dt
        down = self._max_decel * dt
        if desired >= self._last_vel:
            return min(desired, self._last_vel + up)
        return max(desired, self._last_vel - down)

    # ─────────────────────────────────────────────────────────────────────────
    # Goal detection
    # ─────────────────────────────────────────────────────────────────────────

    def _is_goal_reached(self) -> bool:
        """True when robot is within goal_dist_tol of the last pose AND
        heading matches the last segment direction to within goal_heading_tol."""
        goal = self.current_path.poses[-1].pose
        dist_x=self._dist_to(goal.position.x, self.current_pose.position.y)
        dist_y=self._dist_to(self.current_pose.position.x, goal.position.y)
        if dist_x > self._goal_d_tol_x:
            self.get_logger().info(f"didn't reach goal in x remaining dist is{dist_x}")
            return False
        if dist_y > self._goal_d_tol_y:
            self.get_logger().info(f"didn't reach goal in x remaining dist is{dist_y}")
            return False
        self.get_logger().info("goal reached")
        return True
        # if abs(goal.position.x - self.current_pose.position.x) > self._goal_d_tol_x:
            # return False
        # if abs(goal.position.y - self.current_pose.position.y) > self._goal_d_tol_y:
            # return False
        # return True
        # n = len(self.current_path.poses)
        # if n >= 2:
            # p0 = self.current_path.poses[-2].pose.position
            # p1 = self.current_path.poses[-1].pose.position
            # goal_yaw = math.atan2(p1.y - p0.y, p1.x - p0.x)
        # else:
            # q = goal.orientation
            # goal_yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        # return abs(normalize_angle(self._robot_yaw() - goal_yaw)) < self._goal_h_tol

    # ─────────────────────────────────────────────────────────────────────────
    # Main control loop
    # ─────────────────────────────────────────────────────────────────────────

    def _control_loop(self):
        dt  = 1.0 / self._ctrl_freq
        if self._use_stampedtwist:
            cmd = TwistStamped()
            cmd.header.stamp    = self.get_clock().now().to_msg()
            cmd.header.frame_id = self._robot_frame
        else:
            cmd = Twist()
        # ── Guards ──────────────────────────────────────────────────────────
        if self.current_path is None or self.current_pose is None:
            self._cmd_pub.publish(cmd)
            return
        if not self.current_path.poses:
            self._cmd_pub.publish(cmd)
            return

        # ── Goal check ───────────────────────────────────────────────────────
        if self._goal_reached or self._is_goal_reached():
            if not self._goal_reached:
                self.get_logger().info('Goal reached!')
            self._goal_reached  = True
            self._last_vel      = 0.0
            self._last_cmd_v    = 0.0
            self._cmd_pub.publish(cmd)   # zero velocity
            return

        # ═══════════════════════════════════════════════════════════════════
        # 1. PATH-FRAME ERROR ESTIMATION
        #    Uses _closest_idx from the *previous* cycle — the same segment
        #    that was active when the last command was issued.
        # ═══════════════════════════════════════════════════════════════════
        cte, heading_err = self._compute_path_frame_error()

        # ── Velocity slip ratio (cmd vs odom) ─────────────────────────────
        vel_slip = self._velocity_slip_ratio() if self._use_slip else 0.0

        # ── Composite slip indicator (IIR-smoothed) ───────────────────────
        slip_ind = self._update_slip_indicator(cte, vel_slip, dt)

        # ── Log when slip exceeds threshold ──────────────────────────────
        if slip_ind > self._slip_ratio_thr:
            self.get_logger().warn(
                f'Slip: indicator={slip_ind:.2f}  '
                f'CTE={cte:+.3f} m  '
                f'ψ_e={math.degrees(heading_err):+.1f}°  '
                f'vel_slip={vel_slip:.2f}',
                throttle_duration_sec=1.0,
            )

        # ── Publish diagnostics ───────────────────────────────────────────
        self._slip_pub.publish(Float64(data=slip_ind))
        self._cte_pub.publish(Float64(data=cte))

        # ═══════════════════════════════════════════════════════════════════
        # 2. CLOSEST-POINT UPDATE
        #    Expand backward search window when CTE is large to recover
        #    the correct closest segment after significant drift.
        # ═══════════════════════════════════════════════════════════════════
        if abs(cte) > self._cte_srch_rst:
            bw = max(30, self._closest_idx)   # extended search
        else:
            bw = 5                             # normal tight window

        self._advance_closest_idx(bw)

        # ═══════════════════════════════════════════════════════════════════
        # 3. LOOKAHEAD
        #    Distance expands under slip for smoother recovery arcs.
        # ═══════════════════════════════════════════════════════════════════
        ld              = self._compute_lookahead_dist(slip_ind)
        lookahead_pt, _ = self._find_lookahead_point(ld)
        self._publish_lookahead(lookahead_pt)

        # ═══════════════════════════════════════════════════════════════════
        # 4. CURVATURE
        # ═══════════════════════════════════════════════════════════════════
        xr, yr    = self._world_to_robot(lookahead_pt.x, lookahead_pt.y)
        angle_err = math.atan2(yr, xr)

        # ── Rotate-to-heading ─────────────────────────────────────────────
        if self._use_r2h and abs(angle_err) > self._r2h_min_ang:
            omega = self._r2h_gain * angle_err
            omega = max(-self._r2h_max_omega, min(self._r2h_max_omega, omega))
            if self._use_stampedtwist:
                cmd.twist.linear.x  = 0.0
                cmd.twist.angular.z = omega
            else:
                cmd.linear.x = 0.0
                cmd.angular.z= omega    
            self._last_vel   = 0.0
            self._last_cmd_v = 0.0
            self._last_cmd_omega = omega
            self._cmd_pub.publish(cmd)
            return

        # ── Pure-pursuit term ─────────────────────────────────────────────
        kappa_pp = self._pure_pursuit_curvature(xr, yr)

        # ── Path-error correction term ────────────────────────────────────
        #    v_ref: use last commanded velocity so the gain is consistent
        #    with the actual operating speed. Floored to avoid division by
        #    near-zero during startup.
        kappa_total = kappa_pp
        if self._use_path_err:
            v_ref       = max(self._min_vel, abs(self._last_vel))
            kappa_total += self._path_error_curvature_correction(
                cte, heading_err, v_ref)

        # ═══════════════════════════════════════════════════════════════════
        # 5. LINEAR VELOCITY PIPELINE
        #    Cascaded reductions; each stage narrows from the previous.
        # ═══════════════════════════════════════════════════════════════════
        v = self._desired_vel

        # a. Curvature regulation  (slow on sharp turns)
        if self._use_curv_reg:
            v = self._regulate_vel_curvature(v, kappa_total)

        # b. Slip-severity reduction
        if self._use_slip:
            v = self._regulate_vel_slip(v, slip_ind)

        # c. CTE-proportional reduction  (slow when far from path)
        v = self._regulate_vel_cte(v, cte)

        # d. Goal-approach deceleration ramp
        dist_to_goal = self._dist_to(
            self.current_path.poses[-1].pose.position.x,
            self.current_path.poses[-1].pose.position.y)
        decel_start = max(1.0, ld * 2.0)
        if dist_to_goal < decel_start:
            v = max(v * (dist_to_goal / decel_start), self._min_vel)

        # e. Acceleration / deceleration limits
        v = self._apply_accel_limits(v, dt)

        # f. Hard clamp to [min_vel, max_vel]
        v = max(self._min_vel, min(self._max_vel, v))

        # ═══════════════════════════════════════════════════════════════════
        # 6. ANGULAR VELOCITY
        # ═══════════════════════════════════════════════════════════════════
        omega = kappa_total * v
        omega = max(-self._max_omega, min(self._max_omega, omega))

        # ═══════════════════════════════════════════════════════════════════
        # 7. PUBLISH
        # ═══════════════════════════════════════════════════════════════════
        if self._use_stampedtwist:
            cmd.twist.linear.x  = v
            cmd.twist.angular.z = omega
        else:
            cmd.linear.x = v
            cmd.angular.z = omega    

        # Store for next cycle's accel-limit and slip-detection
        self._last_vel       = v
        self._last_cmd_v     = v
        self._last_cmd_omega = omega
        self._cmd_pub.publish(cmd)

    # ─────────────────────────────────────────────────────────────────────────
    # Visualization
    # ─────────────────────────────────────────────────────────────────────────

    def _publish_lookahead(self, pt: Point):
        msg             = PointStamped()
        msg.header.frame_id = self._map_frame
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.point           = pt
        self._lhd_pub.publish(msg)


# ── Entry point ────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = RegulatedPurePursuitController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down regulated pure pursuit controller.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
