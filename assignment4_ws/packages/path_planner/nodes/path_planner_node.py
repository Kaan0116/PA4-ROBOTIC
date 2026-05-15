#!/usr/bin/env python3
"""
Assignment 4 – Path Planning with A* and DWA Local Planner
Duckietown / DTS node (dts devel build -f && dts devel run)

Tasks covered:
  1. A* global path on obstacle-free occupancy grid
  2. DWA local planner (v, omega sampling)
  3. Obstacle avoidance with inflation
  4. RViz visualization (global path, candidates, best traj, obstacles)
  5. ToF-based runtime obstacle detection (bonus – mandatory)
"""

import os
import threading
import numpy as np
import rospy

from duckietown.dtros import DTROS, NodeType
from duckietown_msgs.msg import WheelsCmdStamped, Pose2DStamped
from sensor_msgs.msg import Range
from nav_msgs.msg import Path, OccupancyGrid, MapMetaData
from geometry_msgs.msg import (PoseStamped, Pose, Point, Quaternion,
                                Vector3)
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header, ColorRGBA

import sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from path_planner.a_star import a_star_search
from path_planner.dwa_planner import DWAPlanner


# ──────────────────────────────────────────────────────────────────────────────
class PathPlannerNode(DTROS):

    def __init__(self, node_name):
        super().__init__(node_name=node_name, node_type=NodeType.PLANNING)

        veh = os.environ.get('VEHICLE_NAME', 'duckiebot')

        # ── Load params ────────────────────────────────────────────────────
        def p(key):
            return rospy.get_param(f'~{key}')

        self.map_w   = p('map_width')
        self.map_h   = p('map_height')
        self.res     = p('map_resolution')
        self.start   = [p('start_x'), p('start_y')]
        self.goal    = [p('goal_x'),  p('goal_y')]
        self.ctrl_hz = p('control_rate')

        # known obstacle — sadece use_known_obstacle: true ise yüklenir
        if p('use_known_obstacle'):
            self.known_obstacles = [
                [p('obstacle_x'), p('obstacle_y'), p('obstacle_radius')]
            ]
            rospy.loginfo("Mode: KNOWN obstacle (Task 3)")
        else:
            self.known_obstacles = []
            rospy.loginfo("Mode: UNKNOWN obstacle (Task 5 bonus) — ToF detection active")

        self.wp_tol   = p('waypoint_tolerance')
        self.goal_tol = p('goal_tolerance')

        self.baseline       = p('wheel_baseline')
        self.max_wheel_spd  = p('max_wheel_speed')

        self.tof_max     = p('tof_detection_range')
        self.tof_min     = p('tof_min_valid_range')
        self.det_obs_r   = p('detected_obstacle_radius')
        self.tof_merge   = p('tof_merge_dist')

        # DWA params dict (passed directly to planner)
        dwa_keys = ['dwa_max_speed','dwa_min_speed','dwa_max_omega',
                    'dwa_max_accel','dwa_max_d_omega','dwa_dt','dwa_horizon',
                    'dwa_v_samples','dwa_omega_samples',
                    'dwa_dist_to_goal_gain','dwa_path_dist_gain',
                    'dwa_obstacle_gain','dwa_speed_cost_gain',
                    'robot_radius','safety_margin']
        dwa_params = {k: rospy.get_param(f'~{k}') for k in dwa_keys}

        # ── Build obstacle-free grid and run A* ────────────────────────────
        self.grid_rows = int(round(self.map_h / self.res))
        self.grid_cols = int(round(self.map_w / self.res))
        grid = np.zeros((self.grid_rows, self.grid_cols), dtype=np.int8)

        start_cell = self._world_to_cell(self.start[0], self.start[1])
        goal_cell  = self._world_to_cell(self.goal[0],  self.goal[1])

        rospy.loginfo(f"A*: grid {self.grid_rows}x{self.grid_cols}, "
                      f"start={start_cell}, goal={goal_cell}")

        path_cells = a_star_search(grid, start_cell, goal_cell)

        if path_cells is None:
            rospy.logerr("A* failed to find a path!")
            self.global_path = [self.start, self.goal]
        else:
            self.global_path = [self._cell_to_world(r, c) for (r, c) in path_cells]
            rospy.loginfo(f"A* found path: {len(self.global_path)} waypoints")

        # ── DWA planner ────────────────────────────────────────────────────
        self.dwa = DWAPlanner(dwa_params)

        # ── State ──────────────────────────────────────────────────────────
        self.pose = [self.start[0], self.start[1], 0.0]  # x, y, theta
        self.vel  = [0.0, 0.0]                            # v, omega
        self.pose_lock = threading.Lock()

        self.detected_obstacles = []
        self.obs_lock = threading.Lock()

        self.wp_idx  = 0
        self.arrived = False

        # last DWA output for visualization
        self.last_all_trajs  = []
        self.last_best_traj  = None

        # ── Publishers ─────────────────────────────────────────────────────
        self._pub_cmd = rospy.Publisher(
            f'/{veh}/wheels_driver_node/wheels_cmd',
            WheelsCmdStamped, queue_size=1)

        self._pub_markers = rospy.Publisher(
            '/path_planner/markers', MarkerArray, queue_size=1)

        self._pub_grid = rospy.Publisher(
            '/path_planner/map', OccupancyGrid, queue_size=1, latch=True)

        self._pub_path = rospy.Publisher(
            '/path_planner/global_path', Path, queue_size=1, latch=True)

        # ── Subscribers ────────────────────────────────────────────────────
        rospy.Subscriber(
            f'/{veh}/deadreckoning_node/pose',
            Pose2DStamped, self._cb_pose)

        rospy.Subscriber(
            f'/{veh}/front_center_tof_driver_node/range',
            Range, self._cb_tof)

        rospy.loginfo("PathPlannerNode initialised. Starting control loop.")

    # ──────────────────────────────────────────────────────────────────────
    # ROS callbacks
    # ──────────────────────────────────────────────────────────────────────

    def _cb_pose(self, msg):
        with self.pose_lock:
            self.pose = [msg.x, msg.y, msg.theta]

    def _cb_tof(self, msg):
        """Bonus task: detect unknown obstacle with ToF sensor."""
        d = msg.range
        if d < self.tof_min or d > self.tof_max:
            return  # out of valid range or no detection

        with self.pose_lock:
            rx, ry, rtheta = self.pose[:]

        # Obstacle is straight ahead at distance d
        ox = rx + d * np.cos(rtheta)
        oy = ry + d * np.sin(rtheta)

        # Avoid adding known obstacle again
        for (kx, ky, _) in self.known_obstacles:
            if np.hypot(ox - kx, oy - ky) < self.tof_merge:
                return

        with self.obs_lock:
            for (ex, ey, _) in self.detected_obstacles:
                if np.hypot(ox - ex, oy - ey) < self.tof_merge:
                    return  # already tracked
            self.detected_obstacles.append([ox, oy, self.det_obs_r])
            rospy.logwarn(f"[ToF] New obstacle detected at ({ox:.2f}, {oy:.2f})")

    # ──────────────────────────────────────────────────────────────────────
    # Main loop
    # ──────────────────────────────────────────────────────────────────────

    def run(self):
        # Publish static artefacts once
        self._publish_static_path()
        self._publish_grid()

        rate = rospy.Rate(self.ctrl_hz)
        while not rospy.is_shutdown():
            self._control_step()
            self._publish_markers()
            rate.sleep()

    # ──────────────────────────────────────────────────────────────────────
    # Control
    # ──────────────────────────────────────────────────────────────────────

    def _control_step(self):
        if self.arrived:
            self._send_cmd(0.0, 0.0)
            return

        with self.pose_lock:
            px, py, ptheta = self.pose[:]

        # Check goal
        if np.hypot(px - self.goal[0], py - self.goal[1]) < self.goal_tol:
            rospy.loginfo("Goal reached!")
            self.arrived = True
            self._send_cmd(0.0, 0.0)
            return

        # Advance waypoint index
        while self.wp_idx < len(self.global_path) - 1:
            wx, wy = self.global_path[self.wp_idx]
            if np.hypot(px - wx, py - wy) < self.wp_tol:
                self.wp_idx += 1
            else:
                break

        # Build obstacle list (known + runtime-detected)
        with self.obs_lock:
            all_obs = list(self.known_obstacles) + list(self.detected_obstacles)

        # Remaining path as DWA guidance
        remaining_path = self.global_path[self.wp_idx:]

        state = [px, py, ptheta, self.vel[0], self.vel[1]]
        best_v, best_w, all_trajs, best_traj = self.dwa.plan(
            state, self.goal, all_obs, remaining_path)

        self.vel = [best_v, best_w]
        self.last_all_trajs = all_trajs
        self.last_best_traj = best_traj

        self._send_cmd(best_v, best_w)

    def _send_cmd(self, v, omega):
        vl = (v - omega * self.baseline / 2.0) / self.max_wheel_spd
        vr = (v + omega * self.baseline / 2.0) / self.max_wheel_spd
        vl = float(np.clip(vl, -1.0, 1.0))
        vr = float(np.clip(vr, -1.0, 1.0))

        cmd = WheelsCmdStamped()
        cmd.header.stamp = rospy.Time.now()
        cmd.vel_left  = vl
        cmd.vel_right = vr
        self._pub_cmd.publish(cmd)

    # ──────────────────────────────────────────────────────────────────────
    # Coordinate helpers
    # ──────────────────────────────────────────────────────────────────────

    def _world_to_cell(self, x, y):
        r = int(np.clip(y / self.res, 0, self.grid_rows - 1))
        c = int(np.clip(x / self.res, 0, self.grid_cols - 1))
        return (r, c)

    def _cell_to_world(self, r, c):
        return [c * self.res + self.res / 2, r * self.res + self.res / 2]

    # ──────────────────────────────────────────────────────────────────────
    # Visualization
    # ──────────────────────────────────────────────────────────────────────

    def _publish_static_path(self):
        path_msg = Path()
        path_msg.header = Header(frame_id='map', stamp=rospy.Time.now())
        for (wx, wy) in self.global_path:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position = Point(wx, wy, 0.0)
            ps.pose.orientation = Quaternion(0, 0, 0, 1)
            path_msg.poses.append(ps)
        self._pub_path.publish(path_msg)

    def _publish_grid(self):
        og = OccupancyGrid()
        og.header = Header(frame_id='map', stamp=rospy.Time.now())
        og.info = MapMetaData()
        og.info.resolution = self.res
        og.info.width  = self.grid_cols
        og.info.height = self.grid_rows
        og.info.origin = Pose(Point(0, 0, 0), Quaternion(0, 0, 0, 1))
        og.data = [0] * (self.grid_rows * self.grid_cols)
        self._pub_grid.publish(og)

    def _publish_markers(self):
        ma = MarkerArray()
        t = rospy.Time.now()
        mid = 0

        with self.pose_lock:
            px, py, ptheta = self.pose[:]

        with self.obs_lock:
            all_obs = list(self.known_obstacles) + list(self.detected_obstacles)
            n_known = len(self.known_obstacles)

        # ── 1. Robot cylinder ──────────────────────────────────────────────
        m = Marker()
        m.header = Header(frame_id='map', stamp=t)
        m.ns = 'robot'; m.id = mid; mid += 1
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position = Point(px, py, 0.1)
        m.pose.orientation = Quaternion(0, 0, 0, 1)
        m.scale = Vector3(self.dwa.robot_r * 2, self.dwa.robot_r * 2, 0.2)
        m.color = ColorRGBA(1.0, 1.0, 1.0, 0.9)
        ma.markers.append(m)

        # ── 2. Sensing area (ToF range circle) ────────────────────────────
        m = Marker()
        m.header = Header(frame_id='map', stamp=t)
        m.ns = 'sensing'; m.id = mid; mid += 1
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position = Point(px, py, 0.0)
        m.pose.orientation = Quaternion(0, 0, 0, 1)
        d = self.tof_max * 2
        m.scale = Vector3(d, d, 0.01)
        m.color = ColorRGBA(1.0, 1.0, 0.0, 0.15)
        ma.markers.append(m)

        # ── 3. DWA candidate trajectories (gray) ──────────────────────────
        for i, (traj, is_col) in enumerate(self.last_all_trajs):
            m = Marker()
            m.header = Header(frame_id='map', stamp=t)
            m.ns = 'candidates'; m.id = mid; mid += 1
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = 0.005
            if is_col:
                m.color = ColorRGBA(0.8, 0.1, 0.1, 0.3)
            else:
                m.color = ColorRGBA(0.6, 0.6, 0.6, 0.3)
            m.points = [Point(x, y, 0.02) for (x, y) in traj]
            ma.markers.append(m)

        # ── 4. Best trajectory (green) ────────────────────────────────────
        if self.last_best_traj:
            m = Marker()
            m.header = Header(frame_id='map', stamp=t)
            m.ns = 'best_traj'; m.id = mid; mid += 1
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = 0.018
            m.color = ColorRGBA(0.0, 1.0, 0.2, 0.95)
            m.points = [Point(x, y, 0.05) for (x, y) in self.last_best_traj]
            ma.markers.append(m)

        # ── 5. Obstacles: body + inflated boundary ─────────────────────────
        inflated_r = self.dwa.inflated_r
        for i, (ox, oy, or_) in enumerate(all_obs):
            is_detected = i >= n_known
            color = (ColorRGBA(0.8, 0.2, 0.8, 0.9) if is_detected
                     else ColorRGBA(1.0, 0.2, 0.2, 0.9))

            # Body
            m = Marker()
            m.header = Header(frame_id='map', stamp=t)
            m.ns = 'obs_body'; m.id = mid; mid += 1
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position = Point(ox, oy, 0.15)
            m.pose.orientation = Quaternion(0, 0, 0, 1)
            m.scale = Vector3(or_ * 2, or_ * 2, 0.3)
            m.color = color
            ma.markers.append(m)

            # Inflated boundary
            m = Marker()
            m.header = Header(frame_id='map', stamp=t)
            m.ns = 'obs_inflate'; m.id = mid; mid += 1
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position = Point(ox, oy, 0.01)
            m.pose.orientation = Quaternion(0, 0, 0, 1)
            ri = (or_ + inflated_r) * 2
            m.scale = Vector3(ri, ri, 0.02)
            m.color = ColorRGBA(1.0, 0.5, 0.0, 0.25)
            ma.markers.append(m)

        # ── 6. Goal marker ────────────────────────────────────────────────
        m = Marker()
        m.header = Header(frame_id='map', stamp=t)
        m.ns = 'goal'; m.id = mid; mid += 1
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position = Point(self.goal[0], self.goal[1], 0.1)
        m.pose.orientation = Quaternion(0, 0, 0, 1)
        m.scale = Vector3(0.12, 0.12, 0.12)
        m.color = ColorRGBA(0.0, 0.8, 1.0, 1.0)
        ma.markers.append(m)

        self._pub_markers.publish(ma)


# ──────────────────────────────────────────────────────────────────────────────
if __name__ == '__main__':
    node = PathPlannerNode(node_name='path_planner_node')
    node.run()
    rospy.spin()
