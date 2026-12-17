#!/usr/bin/python3
# -*- coding:utf-8 -*-
import json
import math
import threading
import time
import rospy
import actionlib
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import PoseStamped, WrenchStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import (
    CtlCommandAction,
    CtlCommandGoal,
    CtlCommandResult,
    CtlStatus,
    CtlStatusType,
    Navigation,
)


# Physical and linear control constants (matched to sim.yaml Int-Ball2 specs).
VEHICLE_MASS_KG = 3.216
CONTROL_RATE_HZ = 20.0

# Fast linear velocity profile + linear PD force controller parameters.
MAX_LINEAR_SPEED_MPS = 0.40     # Cruise speed limit [m/s]
LINEAR_VEL_GAIN = 0.60          # Linear proportional velocity gain v = k * d [1/s]
BRAKE_ACCEL_MPS2 = 0.030        # Braking deceleration [m/s^2]
VEL_TAU_SEC = 0.75              # Velocity tracking time constant [s] -> Kp/Kd damping
POS_INTEGRAL_GAIN = 0.35        # Integral gain near target to cancel airflow bias
POS_INTEGRAL_ACTIVE_M = 0.25    # Enable integral term within this radius [m]
MAX_INTEGRAL_FORCE_N = 0.025    # Anti-windup force limit [N]
MAX_FORCE_SLEW_N_PER_S = 0.80   # Gentle slew limit without PD phase lag

# Attitude PD controller gains in body frame.
ATT_KP_NM_PER_RAD = 0.025
ATT_KD_NM_PER_RADS = 0.028
MAX_TORQUE_NM = 0.012

# Body-frame thruster limits (leave margin below sim.yaml 8-fan saturation).
MAX_FORCE_BODY_N = (0.17, 0.095, 0.115)

# SafeArea guard bounds [m] in iss_body frame (with small margin for boundary checkpoints).
SAFE_AREA_MIN = (0.15, -0.82, -0.03)
SAFE_AREA_MAX = (7.05, 0.87, 1.71)

# Open center-corridor bounds inside Kibo JPM to avoid racks, handrails, and Airlock pedestal.
CORRIDOR_MIN = (0.60, -0.25, 0.45)
CORRIDOR_MAX = (5.80, 0.25, 1.05)
CORRIDOR_WAYPOINT_PASS_RADIUS_M = 0.30
CORRIDOR_DETOUR_MIN_DIST_M = 1.30

# Checkpoint settling thresholds and timeouts (in ROS simulation seconds).
SETTLE_HOLD_SEC = 0.30          # >1 cycle of judge.py 5Hz pose callback
FINAL_POS_TOL_M = 0.06          # Lv3 radius is 0.10 m
FINAL_ANGLE_TOL_DEG = 6.5       # Lv3 angle bands are 10 deg
FINAL_SPEED_TOL_MPS = 0.03
FINAL_ANG_SPEED_TOL = 0.08
MAX_STALL_REARMS = 2            # Re-arm wrench control this many times before falling back
SOFT_RELAX_SIM_SEC = 34.0
HARD_TIMEOUT_SIM_SEC = 55.0
STUCK_WINDOW_SIM_SEC = 6.0
STUCK_MIN_PROGRESS_M = 0.04
NAV_WAIT_TIMEOUT_SEC = 5.0


def _vec_norm(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _vec_sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _normalize_vec(v):
    n = _vec_norm(v)
    if n <= 1e-9:
        return [0.0, 0.0, 0.0]
    return [v[0] / n, v[1] / n, v[2] / n]


def _normalize_quat(q):
    qx, qy, qz, qw = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    return [qx / norm, qy / norm, qz / norm, qw / norm]


def _quat_conj(q):
    return [-q[0], -q[1], -q[2], q[3]]


def _quat_mul(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return [
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ]


def _rotate_vec_by_quat(v, q):
    qn = _normalize_quat(q)
    vq = [float(v[0]), float(v[1]), float(v[2]), 0.0]
    res = _quat_mul(_quat_mul(qn, vq), _quat_conj(qn))
    return [res[0], res[1], res[2]]


def _clamp(val, lo, hi):
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def _twist_angle_deg(q, axis):
    qx, qy, qz, qw = _normalize_quat(q)
    if qw < 0.0:
        qx, qy, qz, qw = -qx, -qy, -qz, -qw
    dot = qx * axis[0] + qy * axis[1] + qz * axis[2]
    return math.degrees(2.0 * math.atan2(dot, qw))


def _wrap_angle_deg(angle_deg):
    return (angle_deg + 180.0) % 360.0 - 180.0


def _quat_angle_diff_deg(q1, q2):
    a = _normalize_quat(q1)
    b = _normalize_quat(q2)
    dot = abs(_clamp(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3], -1.0, 1.0))
    return math.degrees(2.0 * math.acos(dot))


def _is_inside_corridor(pos):
    return all(CORRIDOR_MIN[i] <= pos[i] <= CORRIDOR_MAX[i] for i in range(3))


def _project_to_corridor(pos):
    return [_clamp(pos[i], CORRIDOR_MIN[i], CORRIDOR_MAX[i]) for i in range(3)]


class UserTemplate:

    def __init__(self):
        rospy.init_node('krpc_user')

        # Action client
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        # Service client
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        # Publisher for fast direct wrench control
        self.__wrench_pub = rospy.Publisher('/ctl/wrench', WrenchStamped, queue_size=1)

        # State locks & navigation state
        self.__lock = threading.RLock()
        self.__nav_ready = threading.Event()
        self.__user_stop_event = threading.Event()
        self.__control_stop_event = threading.Event()
        self.__nav_pos = None
        self.__nav_quat = None
        self.__nav_vel_world = [0.0, 0.0, 0.0]
        self.__nav_omega_body = [0.0, 0.0, 0.0]
        self.__prev_sample_time = None
        self.__prev_sample_pos = None
        self.__prev_sample_quat = None
        self.__ctl_status_type = CtlStatusType.STAND_BY

        # Active wrench controller target
        self.__wrench_active = False
        self.__target_pos = None
        self.__target_quat = None
        self.__transit_mode = False
        self.__transit_tail_dist = 0.0
        self.__pos_integral = [0.0, 0.0, 0.0]
        self.__prev_force_world = [0.0, 0.0, 0.0]
        self.__last_force_body = [0.0, 0.0, 0.0]
        self.__control_thread = None

        # Subscribers
        self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav, queue_size=10)
        self.__subscriber_ctl_status = rospy.Subscriber('/ctl/status', CtlStatus, self.__callback_ctl_status, queue_size=10)
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE THIS LINE

        # Service server
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)  # DO NOT REMOVE THIS LINE

        self.__started = False
        self.__action_active = False
        rospy.set_param('/ib2_user/ready', True)  # DO NOT REMOVE THIS LINE

    def __sim_time_sec(self):
        ros_now = rospy.Time.now().to_sec()
        if ros_now > 0.0:
            return ros_now
        return time.monotonic()

    def __get_stamp_sec(self, msg):
        try:
            stamp = msg.pose.header.stamp.to_sec()
            if stamp > 0.0:
                return stamp
        except Exception:
            pass
        ros_now = rospy.Time.now().to_sec()
        if ros_now > 0.0:
            return ros_now
        return None

    def __callback_ctl_status(self, data):
        new_status = int(data.type.type)
        with self.__lock:
            old_status = self.__ctl_status_type
            self.__ctl_status_type = new_status
        if new_status != old_status:
            rospy.loginfo('ctl status changed: %d -> %d', old_status, new_status)

    def __callback_nav(self, data):
        pos_msg = data.pose.pose.position
        ori_msg = data.pose.pose.orientation
        pos = [float(pos_msg.x), float(pos_msg.y), float(pos_msg.z)]
        quat = _normalize_quat([ori_msg.x, ori_msg.y, ori_msg.z, ori_msg.w])
        t_now = self.__get_stamp_sec(data)
        if t_now is None:
            t_now = time.monotonic()

        with self.__lock:
            self.__nav_pos = pos
            self.__nav_quat = quat

            if self.__prev_sample_time is None:
                self.__prev_sample_time = t_now
                self.__prev_sample_pos = list(pos)
                self.__prev_sample_quat = list(quat)
            else:
                dt = t_now - self.__prev_sample_time
                if dt < 0.0 or dt >= 0.5:
                    self.__prev_sample_time = t_now
                    self.__prev_sample_pos = list(pos)
                    self.__prev_sample_quat = list(quat)
                elif dt >= 0.04:
                    v_fd = [(pos[i] - self.__prev_sample_pos[i]) / dt for i in range(3)]
                    alpha_v = 1.0 - math.exp(-dt / 0.10)
                    self.__nav_vel_world = [
                        (1.0 - alpha_v) * self.__nav_vel_world[i] + alpha_v * v_fd[i]
                        for i in range(3)
                    ]

                    dq = _quat_mul(_quat_conj(self.__prev_sample_quat), quat)
                    if dq[3] < 0.0:
                        dq = [-dq[0], -dq[1], -dq[2], -dq[3]]
                    omega_fd = [2.0 * dq[i] / dt for i in range(3)]
                    alpha_w = 1.0 - math.exp(-dt / 0.08)
                    self.__nav_omega_body = [
                        (1.0 - alpha_w) * self.__nav_omega_body[i] + alpha_w * omega_fd[i]
                        for i in range(3)
                    ]
                    self.__prev_sample_time = t_now
                    self.__prev_sample_pos = list(pos)
                    self.__prev_sample_quat = list(quat)

            self.__nav_ready.set()

    def __publish_wrench(self, force_body, torque_body):
        msg = WrenchStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'body'
        msg.wrench.force.x = float(force_body[0])
        msg.wrench.force.y = float(force_body[1])
        msg.wrench.force.z = float(force_body[2])
        msg.wrench.torque.x = float(torque_body[0])
        msg.wrench.torque.y = float(torque_body[1])
        msg.wrench.torque.z = float(torque_body[2])
        self.__wrench_pub.publish(msg)

    def __compute_linear_wrench_step(self, dt):
        with self.__lock:
            if not self.__wrench_active or self.__nav_pos is None or self.__target_pos is None:
                return None, None
            if self.__ctl_status_type != CtlStatusType.STAND_BY:
                return None, None
            pos = list(self.__nav_pos)
            quat = list(self.__nav_quat)
            vel_world = list(self.__nav_vel_world)
            omega_body = list(self.__nav_omega_body)
            target_pos = list(self.__target_pos)
            target_quat = list(self.__target_quat)
            transit_mode = self.__transit_mode
            transit_tail_dist = self.__transit_tail_dist

            e_pos = _vec_sub(target_pos, pos)
            dist = _vec_norm(e_pos)

            # Piecewise-linear velocity reference:
            # In transit mode keep cruise speed bounded by total remaining polyline braking distance.
            if dist > 1e-5:
                u_dir = [e_pos[i] / dist for i in range(3)]
                if transit_mode:
                    d_rem = dist + transit_tail_dist
                    v_brake = math.sqrt(2.0 * BRAKE_ACCEL_MPS2 * d_rem)
                    v_mag = min(MAX_LINEAR_SPEED_MPS, v_brake)
                else:
                    v_linear = LINEAR_VEL_GAIN * dist
                    v_brake = math.sqrt(2.0 * BRAKE_ACCEL_MPS2 * dist)
                    v_mag = min(MAX_LINEAR_SPEED_MPS, v_linear, v_brake)
                v_ref = [v_mag * u_dir[i] for i in range(3)]
            else:
                v_ref = [LINEAR_VEL_GAIN * e_pos[i] for i in range(3)]

            if not transit_mode and dist < POS_INTEGRAL_ACTIVE_M:
                max_i = MAX_INTEGRAL_FORCE_N / max(POS_INTEGRAL_GAIN, 1e-6)
                for i in range(3):
                    self.__pos_integral[i] = _clamp(self.__pos_integral[i] + e_pos[i] * dt, -max_i, max_i)
            else:
                for i in range(3):
                    self.__pos_integral[i] *= 0.9

            pos_int = list(self.__pos_integral)

            k_vel = VEHICLE_MASS_KG / VEL_TAU_SEC
            raw_force_world = [
                k_vel * (v_ref[i] - vel_world[i]) + POS_INTEGRAL_GAIN * pos_int[i]
                for i in range(3)
            ]

            # Slew-rate limit world force changes to avoid sharp IMU spikes.
            max_df = MAX_FORCE_SLEW_N_PER_S * dt
            force_world = [
                self.__prev_force_world[i] + _clamp(raw_force_world[i] - self.__prev_force_world[i], -max_df, max_df)
                for i in range(3)
            ]

            # Soft SafeArea wall guard so we never drive past SafeArea boundaries.
            for i in range(3):
                if pos[i] < SAFE_AREA_MIN[i] and force_world[i] < 0.0:
                    force_world[i] = 0.03
                elif pos[i] > SAFE_AREA_MAX[i] and force_world[i] > 0.0:
                    force_world[i] = -0.03

            self.__prev_force_world = list(force_world)

        # Transform world force into body frame and apply direction-preserving saturation.
        force_body = _rotate_vec_by_quat(force_world, _quat_conj(quat))
        scale = 1.0
        for i in range(3):
            mag = abs(force_body[i])
            if mag > MAX_FORCE_BODY_N[i]:
                scale = min(scale, MAX_FORCE_BODY_N[i] / mag)
        if scale < 1.0:
            force_body = [force_body[i] * scale for i in range(3)]

        # Attitude PD control in body frame.
        q_err = _quat_mul(_quat_conj(quat), target_quat)
        if q_err[3] < 0.0:
            q_err = [-q_err[0], -q_err[1], -q_err[2], -q_err[3]]
        vec_norm = _vec_norm(q_err[:3])
        if vec_norm > 1e-8:
            angle = 2.0 * math.atan2(vec_norm, _clamp(q_err[3], -1.0, 1.0))
            rot_err_body = [(angle / vec_norm) * q_err[i] for i in range(3)]
        else:
            rot_err_body = [2.0 * q_err[i] for i in range(3)]

        torque_body = [
            _clamp(ATT_KP_NM_PER_RAD * rot_err_body[i] - ATT_KD_NM_PER_RADS * omega_body[i], -MAX_TORQUE_NM, MAX_TORQUE_NM)
            for i in range(3)
        ]
        return force_body, torque_body

    def __control_loop(self):
        rate = rospy.Rate(CONTROL_RATE_HZ)
        dt = 1.0 / CONTROL_RATE_HZ
        while not rospy.is_shutdown() and not self.__control_stop_event.is_set() and not self.__user_stop_event.is_set():
            force_body, torque_body = self.__compute_linear_wrench_step(dt)
            if force_body is not None:
                with self.__lock:
                    self.__last_force_body = list(force_body)
                self.__publish_wrench(force_body, torque_body)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break

    def __start_wrench_controller(self):
        with self.__lock:
            if self.__control_thread is not None and self.__control_thread.is_alive():
                return
            self.__control_stop_event.clear()
            self.__control_thread = threading.Thread(target=self.__control_loop)
            self.__control_thread.daemon = True
            self.__control_thread.start()

    def __stop_wrench_controller(self, send_zero=True):
        with self.__lock:
            self.__wrench_active = False
            self.__prev_force_world = [0.0, 0.0, 0.0]
        if send_zero:
            try:
                self.__publish_wrench([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
            except Exception:
                pass

    def __shutdown_wrench_controller(self):
        self.__stop_wrench_controller(send_zero=True)
        self.__control_stop_event.set()

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start')
        res = self.__mission_start()
        rospy.loginfo('mission_start result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        res = self.__mission_finished()
        rospy.loginfo('mission_finished result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_checkpoint_passed(self, checkpoint_id):
        rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)
        self.__checkpoint_client.wait_for_server()
        goal = CheckpointPassedGoal()
        goal.checkpoint_id = checkpoint_id
        self.__checkpoint_client.send_goal(goal)
        while not rospy.is_shutdown() and not self.__user_stop_event.is_set():
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                result = self.__checkpoint_client.get_result()
                rospy.loginfo('checkpoint_passed result: %s', result)
                return result.success
        if rospy.is_shutdown() or self.__user_stop_event.is_set():
            self.__checkpoint_client.cancel_goal()
            rospy.logwarn('checkpoint_passed action cancelled by shutdown')
        return False

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint and checkpoint[key] is not None:
                return int(checkpoint[key])
        return None

    def __extract_lv3_radius(self, checkpoint):
        bands = checkpoint.get('score_bands') or checkpoint.get('bands')
        if isinstance(bands, list) and bands:
            best_radius = None
            for band in bands:
                if not isinstance(band, dict):
                    continue
                r = band.get('radius', band.get('margin', band.get('distance')))
                if r is not None:
                    r_val = float(r)
                    if best_radius is None or r_val < best_radius:
                        best_radius = r_val
            if best_radius is not None:
                return best_radius
        return 0.10

    def __extract_lv3_angle(self, attitude, key, default_deg=10.0):
        if not isinstance(attitude, dict):
            return default_deg
        bands = attitude.get(key)
        if isinstance(bands, list) and bands:
            best_angle = None
            for band in bands:
                if not isinstance(band, dict):
                    continue
                a = band.get('angle', band.get('margin', band.get('threshold')))
                if a is not None:
                    a_val = float(a)
                    if best_angle is None or a_val < best_angle:
                        best_angle = a_val
            if best_angle is not None:
                return best_angle
        return default_deg

    def __parse_checkpoint_target(self, checkpoint):
        checkpoint_id = self.__get_checkpoint_id(checkpoint)
        if checkpoint_id is None:
            return None

        position = checkpoint.get('position')
        if not (isinstance(position, list) and len(position) >= 3):
            rospy.logwarn('Invalid position format for checkpoint_id=%d', checkpoint_id)
            return None

        quaternion = [0.0, 0.0, 0.0, 1.0]
        attitude = checkpoint.get('attitude')
        if isinstance(attitude, dict):
            attitude_quaternion = attitude.get('quaternion')
            if isinstance(attitude_quaternion, list) and len(attitude_quaternion) >= 4:
                quaternion = attitude_quaternion
        elif isinstance(checkpoint.get('quaternion'), list) and len(checkpoint['quaternion']) >= 4:
            quaternion = checkpoint['quaternion']

        marker_position = None
        marker_pose = checkpoint.get('marker_pose')
        if isinstance(marker_pose, dict):
            mp = marker_pose.get('position')
            if isinstance(mp, list) and len(mp) >= 3:
                marker_position = [float(mp[0]), float(mp[1]), float(mp[2])]

        return {
            'checkpoint_id': checkpoint_id,
            'position': [float(position[0]), float(position[1]), float(position[2])],
            'quaternion': _normalize_quat(quaternion),
            'marker_position': marker_position,
            'lv3_radius': self.__extract_lv3_radius(checkpoint),
            'lv3_centering_deg': self.__extract_lv3_angle(attitude, 'centering_bands', 10.0),
            'lv3_roll_deg': self.__extract_lv3_angle(attitude, 'roll_bands', 10.0),
        }

    def __plan_checkpoint_route(self, targets, start_pos, goalpoint_id):
        if len(targets) <= 1:
            return list(targets)

        goal_target = None
        middle = []
        for t in targets:
            if goalpoint_id is not None and t['checkpoint_id'] == goalpoint_id and goal_target is None:
                goal_target = t
            else:
                middle.append(t)

        if not middle:
            return [goal_target] if goal_target is not None else []

        # Nearest-neighbor initial tour from start_pos.
        remaining = list(middle)
        route = []
        curr = list(start_pos)
        while remaining:
            best_idx = 0
            best_dist = _vec_norm(_vec_sub(remaining[0]['position'], curr))
            for idx in range(1, len(remaining)):
                d = _vec_norm(_vec_sub(remaining[idx]['position'], curr))
                if d < best_dist:
                    best_dist = d
                    best_idx = idx
            chosen = remaining.pop(best_idx)
            route.append(chosen)
            curr = chosen['position']

        # 2-opt refinement keeping start_pos fixed and goal_target (if any) fixed at the end.
        def path_cost(seq):
            total = _vec_norm(_vec_sub(seq[0]['position'], start_pos))
            for idx in range(len(seq) - 1):
                total += _vec_norm(_vec_sub(seq[idx + 1]['position'], seq[idx]['position']))
            if goal_target is not None:
                total += _vec_norm(_vec_sub(goal_target['position'], seq[-1]['position']))
            return total

        improved = True
        best_cost = path_cost(route)
        n = len(route)
        while improved and n >= 2:
            improved = False
            for i in range(n - 1):
                for j in range(i + 1, n):
                    candidate = route[:i] + list(reversed(route[i:j + 1])) + route[j + 1:]
                    cand_cost = path_cost(candidate)
                    if cand_cost + 1e-6 < best_cost:
                        route = candidate
                        best_cost = cand_cost
                        improved = True

        if goal_target is not None:
            route.append(goal_target)
        return route

    def __resolve_all_checkpoint_targets(self):
        default_targets = [{
            'checkpoint_id': 1,
            'position': [0.0, 0.0, 0.0],
            'quaternion': [0.0, 0.0, 0.0, 1.0],
            'marker_position': None,
            'lv3_radius': 0.10,
            'lv3_centering_deg': 10.0,
            'lv3_roll_deg': 10.0,
        }]

        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        rospy.loginfo('get_checkpoints result: success=%s message=%s', res.success, res.message)
        if not res.success:
            return default_targets

        try:
            payload = json.loads(res.message)
            raw_checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))
            raw_goal_id = payload.get('goalpoint_id')
            goalpoint_id = int(raw_goal_id) if raw_goal_id is not None else None

            targets = []
            for cp in raw_checkpoints:
                if not isinstance(cp, dict):
                    continue
                parsed = self.__parse_checkpoint_target(cp)
                if parsed is not None:
                    targets.append(parsed)

            if not targets:
                rospy.logwarn('No valid checkpoints found in payload; using default target')
                return default_targets

            with self.__lock:
                start_pos = list(self.__nav_pos) if self.__nav_pos is not None else [0.0, 0.0, 0.0]

            ordered = self.__plan_checkpoint_route(targets, start_pos, goalpoint_id)
            rospy.loginfo(
                'Resolved %d checkpoints (goalpoint_id=%s) in optimized order: %s',
                len(ordered), goalpoint_id, [t['checkpoint_id'] for t in ordered]
            )
            return ordered
        except Exception as e:
            rospy.logwarn('Failed to parse checkpoints payload: %s', e)
            return default_targets

    def __build_corridor_waypoints(self, start_pos, target_pos):
        """Build intermediate center-aisle transit waypoints to avoid walls, handrails, and Airlock step."""
        direct_dist = _vec_norm(_vec_sub(target_pos, start_pos))
        near_airlock = (start_pos[0] > 5.80 or target_pos[0] > 5.80) and (start_pos[2] > 1.10 or target_pos[2] > 1.10)
        cross_module = (start_pos[1] * target_pos[1] < 0.0 and abs(start_pos[1] - target_pos[1]) > 0.55)
        needs_detour = near_airlock or cross_module or direct_dist > CORRIDOR_DETOUR_MIN_DIST_M
        if not needs_detour:
            return []

        waypoints = []
        if not _is_inside_corridor(start_pos):
            exit_wp = _project_to_corridor(start_pos)
            if _vec_norm(_vec_sub(exit_wp, start_pos)) > 0.15 and _vec_norm(_vec_sub(target_pos, exit_wp)) > 0.25:
                waypoints.append(exit_wp)

        if not _is_inside_corridor(target_pos):
            entry_wp = _project_to_corridor(target_pos)
            if (not waypoints or _vec_norm(_vec_sub(entry_wp, waypoints[-1])) > 0.25) and _vec_norm(_vec_sub(target_pos, entry_wp)) > 0.20:
                waypoints.append(entry_wp)

        return waypoints

    def __evaluate_alignment_errors(self, pos, quat, target):
        dist = _vec_norm(_vec_sub(target['position'], pos))
        marker_pos = target.get('marker_position')
        if marker_pos is not None:
            view_axis = _normalize_vec(_vec_sub(marker_pos, pos))
            cam_forward = _normalize_vec(_rotate_vec_by_quat([1.0, 0.0, 0.0], quat))
            dot = _clamp(cam_forward[0] * view_axis[0] + cam_forward[1] * view_axis[1] + cam_forward[2] * view_axis[2], -1.0, 1.0)
            centering_deg = math.degrees(math.acos(dot))
            roll_actual = _twist_angle_deg(quat, view_axis)
            roll_target = _twist_angle_deg(target['quaternion'], view_axis)
            roll_deg = abs(_wrap_angle_deg(roll_actual - roll_target))
        else:
            ang_diff = _quat_angle_diff_deg(quat, target['quaternion'])
            centering_deg = ang_diff
            roll_deg = ang_diff
        return dist, centering_deg, roll_deg

    def __send_ctl_pose_action(self, position, quaternion):
        target = PoseStamped()
        target.header.frame_id = 'iss_body'
        target.pose.position.x = position[0]
        target.pose.position.y = position[1]
        target.pose.position.z = position[2]
        target.pose.orientation.x = quaternion[0]
        target.pose.orientation.y = quaternion[1]
        target.pose.orientation.z = quaternion[2]
        target.pose.orientation.w = quaternion[3]

        command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
        goal = CtlCommandGoal(target=target, type=command_type)

        self.__command.wait_for_server()
        self.__action_active = True
        try:
            self.__command.send_goal(goal)
            while not rospy.is_shutdown() and not self.__user_stop_event.is_set():
                if self.__command.wait_for_result(rospy.Duration(0.2)):
                    result = self.__command.get_result()
                    rospy.loginfo('move command result: %s', result)
                    return result.type == CtlCommandResult.TERMINATE_SUCCESS
            if rospy.is_shutdown() or self.__user_stop_event.is_set():
                self.__command.cancel_goal()
                rospy.logwarn('move command cancelled by node shutdown')
            return False
        finally:
            self.__action_active = False

    def __move_to_checkpoint_action(self, checkpoint_target):
        position = checkpoint_target['position']
        quaternion = checkpoint_target['quaternion']
        with self.__lock:
            start_pos = list(self.__nav_pos) if self.__nav_pos is not None else None

        if start_pos is not None:
            for wp in self.__build_corridor_waypoints(start_pos, position):
                rospy.loginfo(
                    'action transit waypoint for checkpoint_id=%d: x=%.3f y=%.3f z=%.3f',
                    checkpoint_target['checkpoint_id'], wp[0], wp[1], wp[2]
                )
                self.__send_ctl_pose_action(wp, quaternion)

        rospy.loginfo(
            'action moving to checkpoint_id=%d: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
            checkpoint_target['checkpoint_id'],
            position[0], position[1], position[2],
            quaternion[0], quaternion[1], quaternion[2], quaternion[3]
        )
        return self.__send_ctl_pose_action(position, quaternion)

    def __log_debug(self, label, goal_pos):
        with self.__lock:
            pos = list(self.__nav_pos)
            vel = list(self.__nav_vel_world)
            status = self.__ctl_status_type
            force = list(self.__last_force_body)
        rospy.loginfo(
            'dbg %s: pos=(%.2f,%.2f,%.2f) goal=(%.2f,%.2f,%.2f) |v|=%.3f force_body=(%.3f,%.3f,%.3f) ctl=%d',
            label, pos[0], pos[1], pos[2], goal_pos[0], goal_pos[1], goal_pos[2],
            _vec_norm(vel), force[0], force[1], force[2], status
        )

    def __rearm_wrench(self, rate):
        """Zero the wrench briefly and reset controller state, then resume."""
        with self.__lock:
            self.__wrench_active = False
            self.__prev_force_world = [0.0, 0.0, 0.0]
            self.__pos_integral = [0.0, 0.0, 0.0]
        for _ in range(6):
            self.__publish_wrench([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break
        with self.__lock:
            self.__wrench_active = True

    def __move_to_checkpoint_wrench(self, target):
        position = target['position']
        quaternion = target['quaternion']

        with self.__lock:
            if self.__ctl_status_type != CtlStatusType.STAND_BY:
                rospy.logwarn(
                    'ctl_only active (status=%d) before checkpoint_id=%d; using /ctl/command action',
                    self.__ctl_status_type, target['checkpoint_id']
                )
                return self.__move_to_checkpoint_action(target), False
            start_pos = list(self.__nav_pos)

        transit_wps = self.__build_corridor_waypoints(start_pos, position)
        rospy.loginfo(
            'linear-wrench moving to checkpoint_id=%d (via %d corridor wps): x=%.3f y=%.3f z=%.3f',
            target['checkpoint_id'], len(transit_wps), position[0], position[1], position[2]
        )

        self.__start_wrench_controller()
        rate = rospy.Rate(20.0)

        # Phase 1: Pass smoothly through open-corridor transit waypoints without stopping.
        for wp_idx, wp in enumerate(transit_wps):
            tail_pts = transit_wps[wp_idx:] + [position]
            tail_dist = sum(
                _vec_norm(_vec_sub(tail_pts[k + 1], tail_pts[k]))
                for k in range(len(tail_pts) - 1)
            )
            with self.__lock:
                self.__target_pos = list(wp)
                self.__target_quat = list(quaternion)
                self.__transit_mode = True
                self.__transit_tail_dist = tail_dist
                self.__pos_integral = [0.0, 0.0, 0.0]
                self.__wrench_active = True

            wp_start_sim = self.__sim_time_sec()
            last_prog_sim = wp_start_sim
            last_prog_pos = list(start_pos)
            stall_rearms = 0
            last_dbg_sim = wp_start_sim

            while not rospy.is_shutdown() and not self.__user_stop_event.is_set():
                now_sim = self.__sim_time_sec()
                with self.__lock:
                    ctl_status = self.__ctl_status_type
                    pos = list(self.__nav_pos)

                if now_sim - last_dbg_sim >= 3.0:
                    last_dbg_sim = now_sim
                    self.__log_debug('transit wp %d cp=%d' % (wp_idx, target['checkpoint_id']), wp)

                if _vec_norm(_vec_sub(wp, pos)) <= CORRIDOR_WAYPOINT_PASS_RADIUS_M:
                    break

                if ctl_status != CtlStatusType.STAND_BY:
                    rospy.logwarn(
                        'ctl status became %d during transit wp %d for checkpoint_id=%d; switching to /ctl/command',
                        ctl_status, wp_idx, target['checkpoint_id']
                    )
                    self.__stop_wrench_controller(send_zero=False)
                    return self.__move_to_checkpoint_action(target), False

                if _vec_norm(_vec_sub(pos, last_prog_pos)) >= STUCK_MIN_PROGRESS_M:
                    last_prog_pos = list(pos)
                    last_prog_sim = now_sim
                elif now_sim - last_prog_sim >= STUCK_WINDOW_SIM_SEC:
                    if stall_rearms < MAX_STALL_REARMS:
                        stall_rearms += 1
                        rospy.logwarn(
                            'no progress for %.1fs during transit wp %d (checkpoint_id=%d); re-arming wrench control (%d/%d)',
                            STUCK_WINDOW_SIM_SEC, wp_idx, target['checkpoint_id'], stall_rearms, MAX_STALL_REARMS
                        )
                        self.__rearm_wrench(rate)
                        last_prog_sim = self.__sim_time_sec()
                        last_prog_pos = list(pos)
                        continue
                    rospy.logwarn(
                        'no progress after re-arms during transit wp %d for checkpoint_id=%d; recovering via /ctl/command',
                        wp_idx, target['checkpoint_id']
                    )
                    self.__stop_wrench_controller(send_zero=True)
                    return self.__move_to_checkpoint_action(target), False

                if now_sim - wp_start_sim >= 25.0:
                    rospy.logwarn('transit wp %d timed out for checkpoint_id=%d; proceeding to target', wp_idx, target['checkpoint_id'])
                    break

                try:
                    rate.sleep()
                except rospy.ROSInterruptException:
                    return False, True

        # Phase 2: Final straight-in linear deceleration and Lv3 alignment at target.
        with self.__lock:
            self.__target_pos = list(position)
            self.__target_quat = list(quaternion)
            self.__transit_mode = False
            self.__transit_tail_dist = 0.0
            self.__pos_integral = [0.0, 0.0, 0.0]
            self.__wrench_active = True
            last_prog_pos = list(self.__nav_pos)

        start_sim = self.__sim_time_sec()
        last_prog_sim = start_sim
        settle_since_sim = None
        pos_tol_strict = min(FINAL_POS_TOL_M, 0.6 * target['lv3_radius'])
        cent_tol_strict = min(FINAL_ANGLE_TOL_DEG, 0.65 * target['lv3_centering_deg'])
        roll_tol_strict = min(FINAL_ANGLE_TOL_DEG, 0.65 * target['lv3_roll_deg'])
        stall_rearms = 0
        last_dbg_sim = start_sim

        while not rospy.is_shutdown() and not self.__user_stop_event.is_set():
            now_sim = self.__sim_time_sec()
            elapsed = now_sim - start_sim
            with self.__lock:
                ctl_status = self.__ctl_status_type
                pos = list(self.__nav_pos)
                quat = list(self.__nav_quat)
                speed = _vec_norm(self.__nav_vel_world)
                ang_speed = _vec_norm(self.__nav_omega_body)

            if ctl_status != CtlStatusType.STAND_BY:
                rospy.logwarn(
                    'ctl status became %d during final approach for checkpoint_id=%d; switching to /ctl/command',
                    ctl_status, target['checkpoint_id']
                )
                self.__stop_wrench_controller(send_zero=False)
                return self.__move_to_checkpoint_action(target), False

            dist, centering_deg, roll_deg = self.__evaluate_alignment_errors(pos, quat, target)

            if now_sim - last_dbg_sim >= 3.0:
                last_dbg_sim = now_sim
                self.__log_debug('final cp=%d' % target['checkpoint_id'], position)

            if dist > 0.25:
                if _vec_norm(_vec_sub(pos, last_prog_pos)) >= STUCK_MIN_PROGRESS_M:
                    last_prog_pos = list(pos)
                    last_prog_sim = now_sim
                elif now_sim - last_prog_sim >= STUCK_WINDOW_SIM_SEC:
                    if stall_rearms < MAX_STALL_REARMS:
                        stall_rearms += 1
                        rospy.logwarn(
                            'stalled at dist=%.3fm for %.1fs on checkpoint_id=%d; re-arming wrench control (%d/%d)',
                            dist, STUCK_WINDOW_SIM_SEC, target['checkpoint_id'], stall_rearms, MAX_STALL_REARMS
                        )
                        self.__rearm_wrench(rate)
                        last_prog_sim = self.__sim_time_sec()
                        last_prog_pos = list(pos)
                        continue
                    rospy.logwarn(
                        'stalled at dist=%.3fm after re-arms on checkpoint_id=%d; recovering via /ctl/command',
                        dist, target['checkpoint_id']
                    )
                    self.__stop_wrench_controller(send_zero=True)
                    return self.__move_to_checkpoint_action(target), False

            if elapsed < SOFT_RELAX_SIM_SEC:
                pos_ok = dist <= pos_tol_strict
                cent_ok = centering_deg <= cent_tol_strict
                roll_ok = roll_deg <= roll_tol_strict
                vel_ok = speed <= FINAL_SPEED_TOL_MPS and ang_speed <= FINAL_ANG_SPEED_TOL
                hold_needed = SETTLE_HOLD_SEC
            elif elapsed < HARD_TIMEOUT_SIM_SEC:
                pos_ok = dist <= min(0.085, 0.85 * target['lv3_radius'])
                cent_ok = centering_deg <= min(8.5, 0.85 * target['lv3_centering_deg'])
                roll_ok = roll_deg <= min(8.5, 0.85 * target['lv3_roll_deg'])
                vel_ok = speed <= 0.025 and ang_speed <= 0.08
                hold_needed = 0.35
            else:
                rospy.logwarn(
                    'checkpoint_id=%d reached hard timeout (dist=%.3fm cent=%.1fdeg roll=%.1fdeg); proceeding to notify',
                    target['checkpoint_id'], dist, centering_deg, roll_deg
                )
                return True, True

            if pos_ok and cent_ok and roll_ok and vel_ok:
                if settle_since_sim is None:
                    settle_since_sim = now_sim
                elif now_sim - settle_since_sim >= hold_needed:
                    rospy.loginfo(
                        'settled at checkpoint_id=%d in %.1fs (dist=%.3fm cent=%.1fdeg roll=%.1fdeg speed=%.3fm/s)',
                        target['checkpoint_id'], elapsed, dist, centering_deg, roll_deg, speed
                    )
                    return True, True
            else:
                settle_since_sim = None

            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                return False, True

        return False, True

    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA: define route planning and game-specific flow here.
            # ***********************************************
            use_wrench = self.__nav_ready.wait(timeout=NAV_WAIT_TIMEOUT_SEC)
            if not use_wrench:
                rospy.logwarn('Navigation topic unavailable; falling back to /ctl/command action')

            checkpoint_targets = self.__resolve_all_checkpoint_targets()
            for target in checkpoint_targets:
                if rospy.is_shutdown() or self.__user_stop_event.is_set():
                    return

                if use_wrench:
                    reached, use_wrench = self.__move_to_checkpoint_wrench(target)
                else:
                    reached = self.__move_to_checkpoint_action(target)

                if not reached:
                    rospy.logwarn('Did not cleanly settle at checkpoint_id=%d; continuing to next', target['checkpoint_id'])

                if not self.__notify_checkpoint_passed(target['checkpoint_id']):
                    rospy.logwarn('checkpoint_id=%d pass notification returned false; continuing to next', target['checkpoint_id'])

            self.__shutdown_wrench_controller()
            # ***********************************************

            if not rospy.is_shutdown() and not self.__user_stop_event.is_set():
                self.__notify_mission_finished()
        except Exception as exc:
            rospy.logerr('user flow failed: %s', exc)
        finally:
            self.__shutdown_wrench_controller()

    def __callback_start(self, msg):
        if self.__started:
            rospy.logwarn('start callback is already processed')
            return
        self.__started = True

        rospy.loginfo('start %s', msg)
        self.__run_user_flow(msg)

    def __stop_processing(self, request):
        try:
            self.__user_stop_event.set()
            self.__shutdown_wrench_controller()
            if self.__action_active:
                self.__command.cancel_goal()
            rospy.loginfo('finish processing')
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('stop processing failed: %s', exc)
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()
