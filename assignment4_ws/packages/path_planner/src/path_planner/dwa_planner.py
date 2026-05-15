import numpy as np


class DWAPlanner:
    """
    Dynamic Window Approach local planner.

    state  = [x, y, theta, v, omega]
    goal   = [x, y]
    obstacles = list of [ox, oy, radius]  (already inflated by caller)
    global_path = list of [x, y] world-frame waypoints
    """

    def __init__(self, params):
        self.max_v      = params['dwa_max_speed']
        self.min_v      = params['dwa_min_speed']
        self.max_w      = params['dwa_max_omega']
        self.max_acc    = params['dwa_max_accel']
        self.max_dw     = params['dwa_max_d_omega']
        self.dt         = params['dwa_dt']
        self.horizon    = params['dwa_horizon']
        self.nv         = params['dwa_v_samples']
        self.nw         = params['dwa_omega_samples']

        self.gain_goal  = params['dwa_dist_to_goal_gain']
        self.gain_path  = params['dwa_path_dist_gain']
        self.gain_obs   = params['dwa_obstacle_gain']
        self.gain_speed = params['dwa_speed_cost_gain']

        self.robot_r    = params['robot_radius']
        self.safety_m   = params['safety_margin']
        self.inflated_r = self.robot_r + self.safety_m

        self.steps = max(1, int(self.horizon / self.dt))

    # ------------------------------------------------------------------
    def plan(self, state, goal, obstacles, global_path):
        """
        Returns (best_v, best_omega, all_trajs, best_traj).
        all_trajs : list of (traj, is_collision) for visualization.
        best_traj : list of (x,y) or None if nothing feasible.
        """
        x, y, theta, v, omega = state

        # Dynamic window
        v_lo = max(self.min_v, v - self.max_acc * self.dt)
        v_hi = min(self.max_v, v + self.max_acc * self.dt)
        w_lo = max(-self.max_w, omega - self.max_dw * self.dt)
        w_hi = min(self.max_w,  omega + self.max_dw * self.dt)

        v_arr = np.linspace(v_lo, v_hi, self.nv)
        w_arr = np.linspace(w_lo, w_hi, self.nw)

        best_score = -np.inf
        best_v, best_w = 0.0, 0.0
        best_traj = None
        all_trajs = []

        for vs in v_arr:
            for ws in w_arr:
                traj = self._rollout(x, y, theta, vs, ws)
                collision = self._check_collision(traj, obstacles)
                all_trajs.append((traj, collision))

                if collision:
                    continue

                score = self._score(traj, vs, goal, obstacles, global_path)
                if score > best_score:
                    best_score = score
                    best_v = vs
                    best_w = ws
                    best_traj = traj

        # Fallback: stop if nothing feasible
        if best_traj is None:
            best_v, best_w = 0.0, 0.0

        return best_v, best_w, all_trajs, best_traj

    # ------------------------------------------------------------------
    def _rollout(self, x, y, theta, v, omega):
        traj = []
        for _ in range(self.steps):
            if abs(omega) < 1e-6:
                x += v * np.cos(theta) * self.dt
                y += v * np.sin(theta) * self.dt
            else:
                r = v / omega
                x += r * (np.sin(theta + omega * self.dt) - np.sin(theta))
                y += r * (np.cos(theta) - np.cos(theta + omega * self.dt))
                theta += omega * self.dt
            traj.append((x, y))
        return traj

    def _check_collision(self, traj, obstacles):
        for (ox, oy, or_) in obstacles:
            total_r = or_ + self.inflated_r
            for (tx, ty) in traj:
                if (tx - ox) ** 2 + (ty - oy) ** 2 < total_r ** 2:
                    return True
        return False

    def _score(self, traj, v, goal, obstacles, global_path):
        ex, ey = traj[-1]

        # Distance to goal (minimize → negate)
        goal_score = -np.hypot(ex - goal[0], ey - goal[1]) * self.gain_goal

        # Forward speed (maximize)
        speed_score = v * self.gain_speed

        # Distance to global path (minimize → negate)
        if global_path and len(global_path) > 0:
            pa = np.array(global_path)
            dists = np.hypot(pa[:, 0] - ex, pa[:, 1] - ey)
            path_score = -np.min(dists) * self.gain_path
        else:
            path_score = 0.0

        # Obstacle clearance penalty
        obs_score = 0.0
        for (ox, oy, or_) in obstacles:
            # minimum clearance over entire trajectory
            min_d = min(np.hypot(tx - ox, ty - oy) for tx, ty in traj)
            clearance = max(min_d - or_, 0.01)
            obs_score -= self.gain_obs / clearance

        return goal_score + speed_score + path_score + obs_score
