#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Run the Kibo-RPC mission with shortest-sweep Held-Karp routing, fast exact-center /ctl/wrench, and active hover-hold."""

import json
import math
import os
import threading
import time

import actionlib
import rospy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatus, CtlStatusType
from ib2_msgs.msg import Navigation, NavigationStatus
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from krpc_ib2_msgs.srv import CheckPoints, MissionFinished, MissionStart


class UserTemplate:
    """ROS node that starts, performs, and reports the mission flow."""

    USE_WRENCH_CONTROL = True
    BODY_MASS = 3.216
    BODY_INERTIA = 0.0136
    FAN_MAX_THRUST = 0.06

    # v3 high-speed /ctl/wrench profile: near full 0.06 N fan limit, zero DOB braking drag,
    # anti-overshoot braking boost, and active center-pulling hover-hold during judge RPC.
    WRENCH_FAN_TOTAL_LIMIT = 0.0598
    WRENCH_FAN_FAR_TORQUE_LIMIT = 0.022
    WRENCH_FAN_TORQUE_LIMIT = 0.038
    WRENCH_FAN_CLOSE_TORQUE_LIMIT = 0.044
    WRENCH_CONTROL_DT = 0.03
    LINEAR_MAX_SPEED = 0.55
    LINEAR_VELOCITY_GAIN = 3.05
    LINEAR_ACCEL_GAIN = 4.40
    WRENCH_BRAKE_SAFETY = 0.76
    WRENCH_ROT_BRAKE_SAFETY = 0.68
    WRENCH_NAV_DELAY_COMP = 0.24
    ANGULAR_MAX_SPEED = 0.85
    ANGULAR_RATE_GAIN = 2.15
    ANGULAR_TORQUE_GAIN = 3.75

    # Corner-cut waypoint shift inside Lv3 sphere (0.10 m): cuts path length on turns & final goal
    # while leaving >= 0.062 m margin to the Lv3 boundary; hover-hold pulls toward exact center during RPC.
    CORNER_CUT_MAX_OFFSET = 0.0
    CORNER_CUT_BAND_RATIO = 0.0

    # Fast Lv3 arrival gate + Legal Rolling Fly-By Scan inside the 0.10 m Lv3 sphere:
    # - Triggers /event/checkpoint_passed as soon as IB2 enters the Lv3 sphere moving INWARD
    #   (up to FLYBY_ENTRY_DIST / FLYBY_MAX_INWARD_SPEED) with camera already locked on marker.
    # - During the ~1 s judge window, hover-hold glides IB2 across the sphere toward the exit side
    #   (EXIT_GLIDE_OFFSET = 0.0 m toward next checkpoint) while staying well inside 0.10 m Lv3.
    WRENCH_POS_TOL = 0.070
    WRENCH_ATT_TOL_DEG = 7.2
    WRENCH_VEL_TOL = 0.078
    WRENCH_OMEGA_TOL = 0.100
    WRENCH_HOLD_TIME = 0.04
    FLYBY_ENABLE = True
    FLYBY_ENTRY_DIST = 0.082
    FLYBY_MAX_INWARD_SPEED = 0.135
    FLYBY_MAX_CROSS_SPEED = 0.055
    FLYBY_ATT_TOL_DEG = 6.6
    FLYBY_CRIT_TOL_DEG = 6.6
    EXIT_GLIDE_OFFSET = 0.055
    EXIT_GLIDE_BAND_RATIO = 0.0
    WRENCH_ROT_FAR_DIST = 0.90
    WRENCH_ROT_NEAR_DIST = 0.42
    WRENCH_ROT_FAR_SCALE = 0.28
    WRENCH_VEL_EMA_ALPHA = 0.28

    # Well-damped hover integral (no windup on fast approach).
    WRENCH_HOVER_KI = 0.60
    WRENCH_HOVER_INT_DIST = 0.12
    WRENCH_HOVER_INT_VEL = 0.070
    WRENCH_HOVER_INT_LIMIT = 0.022
    WRENCH_HOVER_THREAD_DT = 0.025
    WRENCH_HOVER_STOP_TIMEOUT = 1.5

    WRENCH_SOFT_POS_TOL = 0.076
    WRENCH_SOFT_PROJ_TOL = 0.084
    WRENCH_SOFT_ANG_TOL_DEG = 7.4
    WRENCH_SOFT_CRIT_TOL_DEG = 7.2
    WRENCH_SOFT_VEL_TOL = 0.076
    WRENCH_SOFT_OMEGA_TOL = 0.100
    WRENCH_SOFT_HOLD_TIME = 0.05

    # 8-fan thrust allocation matrices matching fsm (/fan/Wp, /fan/Wm).
    FAN_WP = (
        (0.0, 0.0, 0.0, 0.0, 0.0, 7.3257),
        (0.0, 0.6027, 0.0, 19.8198, 0.0, 0.0),
        (0.0, 0.6027, 0.4911, 0.0, 13.1935, 0.0),
        (0.0, 0.0, 0.4911, 19.8198, 13.1935, 7.3257),
        (0.3315, 0.0, 0.4911, 19.8198, 0.0, 0.0),
        (0.3315, 0.0, 0.0, 0.0, 13.1935, 0.0),
        (0.3315, 0.6027, 0.0, 19.8198, 13.1935, 7.3257),
        (0.3315, 0.6027, 0.4911, 0.0, 0.0, 7.3257),
    )
    FAN_WM = (
        (0.3315, 0.6027, 0.4911, 19.8198, 13.1935, 0.0),
        (0.3315, 0.0, 0.4911, 0.0, 13.1935, 7.3257),
        (0.3315, 0.0, 0.0, 19.8198, 0.0, 7.3257),
        (0.3315, 0.6027, 0.0, 0.0, 0.0, 0.0),
        (0.0, 0.6027, 0.0, 0.0, 13.1935, 7.3257),
        (0.0, 0.6027, 0.4911, 19.8198, 0.0, 7.3257),
        (0.0, 0.0, 0.4911, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 19.8198, 13.1935, 0.0),
    )

    MISSION_LIMIT = 300.0
    MOVE_TIMEOUT = 65.0
    CHECKPOINT_TIMEOUT = 6.0
    CANCEL_TIMEOUT = 10.0
    CHECKPOINT_CANCEL_TIMEOUT = 4.0
    STOP_CANCEL_WAIT = 1.5
    FINISH_RESERVE = 8.0
    CHECKPOINT_EVENT_RESERVE = 2.0
    MOVE_TIMEOUT_SCALE = 1.50
    MIN_MOVE_TIMEOUT = 13.0
    MAX_MOVE_RETRIES = 1
    MAX_SCORE_CORRECTIONS = 1
    SCORE_RETRY_SLACK = 3.0
    SCORE_RETRY_MARGIN_FACTOR = 1.25
    POSITION_LOCK_MARGIN_RATIO = 0.55
    TOP_BAND_SAFE_MARGIN_RATIO = 0.86
    NAVIGATION_STARTUP_TIMEOUT = 30.0
    EXACT_ROUTE_LIMIT = 14

    # Smooth shortest-sweep isotropic TSP model (avoids long diagonal zigzags and minimizes total turns).
    TRANS_SKIP_THRESHOLD = 0.03
    TRANS_ACCEL_EFF = 0.024
    TRANS_CRUISE_DIST = 1.4
    TRANS_CRUISE_SPEED = 0.28
    ROT_SKIP_THRESHOLD = 0.02
    ROT_ACCEL_EFF = 0.24
    ROT_CRUISE_ANGLE = 1.0
    ROT_CRUISE_SPEED = 0.60
    ROT_TIEBREAK_WEIGHT = 0.35
    ROUTE_SETTLE_TIME = 0.85

    STABLE_LINEAR_SPEED = 0.072
    STABLE_ANGULAR_SPEED = 0.095
    STABLE_HOLD_TIME = 0.05
    STABLE_WAIT_TIMEOUT = 0.40
    READY_NAVIGATION_STATES = (
        NavigationStatus.NAV_FUSION,
        NavigationStatus.NAV_SLAM,
    )

    def __init__(self):
        rospy.init_node('krpc_user')

        self._checkpoint_client = actionlib.SimpleActionClient(
            '/event/checkpoint_passed', CheckpointPassedAction)
        self._command_client = actionlib.SimpleActionClient(
            '/ctl/command', CtlCommandAction)

        self._mission_start = rospy.ServiceProxy(
            '/event/mission_start', MissionStart, persistent=True)
        self._mission_finished = rospy.ServiceProxy(
            '/event/mission_finished', MissionFinished, persistent=True)
        self._checkpoints = rospy.ServiceProxy(
            '/mission/get_checkpoints', CheckPoints, persistent=True)

        self._state_lock = threading.Lock()
        self._started = False
        self._action_active = False
        self._command_safe = True
        self._checkpoint_safe = True
        self._wrench_runtime = self.USE_WRENCH_CONTROL
        self._stop_requested = False
        self._mission_started_at = None
        self._goalpoint_id = None
        self._sim_mode = os.getenv('SIM_MODE', 'regular').strip().lower()
        self._current_position = None
        self._current_orientation = None
        self._linear_velocity = None
        self._angular_velocity = None
        self._linear_speed = None
        self._angular_speed = None
        self._nav_stamp = None
        self._nav_sim_time = None
        self._nav_monotonic = None
        self._navigation_status = NavigationStatus.NAV_OFF
        self._ctl_status = None
        self._last_hover_int_err = [0.0, 0.0, 0.0]

        self._hover_stop_event = threading.Event()
        self._hover_thread = None

        self._wrench_publisher = rospy.Publisher(
            '/ctl/wrench', WrenchStamped, queue_size=1)
        self._ctl_status_subscriber = rospy.Subscriber(
            '/ctl/status', CtlStatus, self._callback_ctl_status)
        self._navigation_subscriber = rospy.Subscriber(
            '/sensor_fusion/navigation', Navigation, self._callback_navigation)

        self._start_subscriber = rospy.Subscriber(
            '/ib2_user/start', UserLogic, self._callback_start)  # DO NOT REMOVE THIS LINE
        self._stop_server = rospy.Service(
            '/ib2_user/stop', StopProcessingUserNode, self._stop_processing)  # DO NOT REMOVE THIS LINE

        rospy.set_param('/ib2_user/ready', True)  # DO NOT REMOVE THIS LINE

    @staticmethod
    def _now_sec():
        sim_now = rospy.Time.now().to_sec()
        if sim_now > 0.0:
            return sim_now
        return time.monotonic()

    def _remaining_time(self):
        if self._mission_started_at is None:
            return self.MISSION_LIMIT
        return max(0.0, self.MISSION_LIMIT - (self._now_sec() - self._mission_started_at))

    def _wait_for_server(self, name, wait_function, reserve=0.0, max_wait=10.0):
        timeout = min(max_wait, self._remaining_time() - reserve)
        if timeout <= 0.0 or not wait_function(rospy.Duration(timeout)):
            rospy.logerr('Timed out waiting for %s', name)
            return False
        return True

    def _call_service_with_reconnect(self, proxy_attr, service_name, service_type, timeout):
        if timeout <= 0.0:
            raise RuntimeError('mission deadline reached before %s' % service_name)
        rospy.wait_for_service(service_name, timeout=timeout)
        proxy = getattr(self, proxy_attr)
        try:
            return proxy()
        except rospy.ServiceException as exc:
            rospy.logwarn('Persistent call to %s failed (%s); reconnecting', service_name, exc)
            try:
                proxy.close()
            except Exception:
                pass
            proxy = rospy.ServiceProxy(service_name, service_type, persistent=False)
            setattr(self, proxy_attr, proxy)
            rospy.wait_for_service(service_name, timeout=max(0.5, min(timeout, 3.0)))
            return proxy()

    def _notify_mission_start(self):
        timeout = min(10.0, self._remaining_time() - self.FINISH_RESERVE)
        if timeout <= 0.0:
            return False
        response = self._call_service_with_reconnect(
            '_mission_start', '/event/mission_start', MissionStart, timeout)
        rospy.loginfo('mission_start: success=%s message=%s', response.success, response.message)
        return response.success

    def _notify_mission_finished(self):
        timeout = min(5.0, self._remaining_time())
        if timeout <= 0.0:
            rospy.logerr('Mission deadline reached before finish notification')
            return False
        response = self._call_service_with_reconnect(
            '_mission_finished', '/event/mission_finished', MissionFinished, timeout)
        rospy.loginfo('mission_finished: success=%s message=%s', response.success, response.message)
        return response.success

    @staticmethod
    def _number_list(value, expected_length, field_name):
        if not isinstance(value, list) or len(value) < expected_length:
            raise ValueError('%s must contain at least %d numbers' % (field_name, expected_length))
        numbers = [float(item) for item in value[:expected_length]]
        if not all(math.isfinite(item) for item in numbers):
            raise ValueError('%s contains a non-finite number' % field_name)
        return numbers

    @staticmethod
    def _parse_bands(raw_bands, attitude=False):
        bands = []
        if not isinstance(raw_bands, list):
            return bands
        for item in raw_bands:
            if not isinstance(item, dict):
                continue
            key = 'angle' if attitude else 'radius'
            fallback = item.get('threshold', item.get('distance') if not attitude else None)
            threshold = item.get(key, item.get('margin', fallback))
            level = item.get('level', item.get('score', item.get('point', item.get('points'))))
            try:
                threshold, level = float(threshold), int(level)
            except (TypeError, ValueError):
                continue
            if math.isfinite(threshold) and threshold >= 0.0:
                bands.append((threshold, level))
        return sorted(bands, key=lambda item: item[0])

    def _parse_checkpoint(self, checkpoint):
        checkpoint_id = checkpoint.get(
            'checkpoint_id', checkpoint.get('checkpointid', checkpoint.get('id')))
        if checkpoint_id is None:
            raise ValueError('checkpoint is missing checkpoint_id')

        position = self._number_list(checkpoint.get('position'), 3, 'position')
        attitude = checkpoint.get('attitude') or {}
        if not isinstance(attitude, dict):
            raise ValueError('attitude must be an object')
        quaternion = attitude.get('quaternion')
        if quaternion is None:
            quaternion = checkpoint.get('quaternion')
        if quaternion is None:
            quaternion = [0.0, 0.0, 0.0, 1.0]
        quaternion = self._number_list(quaternion, 4, 'attitude.quaternion')
        quaternion_norm = math.sqrt(sum(value * value for value in quaternion))
        if quaternion_norm < 1e-9:
            raise ValueError('attitude.quaternion cannot be a zero quaternion')
        quaternion = [value / quaternion_norm for value in quaternion]

        marker_pose = checkpoint.get('marker_pose') or {}
        marker_position = None
        if isinstance(marker_pose, dict) and marker_pose.get('position') is not None:
            marker_position = self._number_list(
                marker_pose.get('position'), 3, 'marker_pose.position')

        distance_bands = self._parse_bands(
            checkpoint.get('score_bands', checkpoint.get('bands')))
        centering_bands = self._parse_bands(attitude.get('centering_bands'), attitude=True)
        roll_bands = self._parse_bands(attitude.get('roll_bands'), attitude=True)

        return {
            'checkpoint_id': int(checkpoint_id),
            'position': position,
            'quaternion': quaternion,
            'marker_position': marker_position,
            'distance_bands': distance_bands or [(0.2, 3), (0.4, 2), (0.6, 1)],
            'centering_bands': centering_bands,
            'roll_bands': roll_bands,
        }

    def _get_checkpoint_targets(self):
        timeout = min(10.0, self._remaining_time() - self.FINISH_RESERVE)
        response = self._call_service_with_reconnect(
            '_checkpoints', '/mission/get_checkpoints', CheckPoints, timeout)
        rospy.loginfo('get_checkpoints: success=%s message=%s', response.success, response.message)
        if not response.success:
            raise RuntimeError('checkpoint service failed: %s' % response.message)

        payload = json.loads(response.message)
        raw_checkpoints = payload.get('checkpoints', payload.get('Checkpoints'))
        if not isinstance(raw_checkpoints, list) or not raw_checkpoints:
            raise ValueError('checkpoint response contains no checkpoints')

        targets = [self._parse_checkpoint(item) for item in raw_checkpoints
                   if isinstance(item, dict)]
        if not targets:
            raise ValueError('checkpoint response contains no valid checkpoint objects')

        targets.sort(key=lambda target: target['checkpoint_id'])
        ids = [target['checkpoint_id'] for target in targets]
        if len(ids) != len(set(ids)):
            raise ValueError('checkpoint response contains duplicate checkpoint IDs')
        goalpoint_id = payload.get('goalpoint_id')
        if goalpoint_id is not None:
            goalpoint_id = int(goalpoint_id)
        self._goalpoint_id = goalpoint_id
        route = self._plan_short_route(targets, goalpoint_id)
        expected_ids = sorted(ids)
        route_ids = [item['checkpoint_id'] for item in route]
        if sorted(route_ids) != expected_ids or len(route_ids) != len(set(route_ids)):
            rospy.logerr('Route planner returned an incomplete route; falling back to checkpoint ID order')
            route = sorted(
                (item for item in targets if item['checkpoint_id'] != goalpoint_id),
                key=lambda target: target['checkpoint_id'])
            if goalpoint_id is not None:
                route.extend(item for item in targets
                             if item['checkpoint_id'] == goalpoint_id)
        rospy.loginfo('Checkpoint route contains all %d points: %s', len(route),
                      [item['checkpoint_id'] for item in route])
        return route

    def _callback_ctl_status(self, message):
        with self._state_lock:
            self._ctl_status = message.type.type

    def _callback_navigation(self, message):
        position = message.pose.pose.position
        coordinates = (position.x, position.y, position.z)
        if not all(math.isfinite(value) for value in coordinates):
            return
        with self._state_lock:
            self._current_position = coordinates
            orientation = message.pose.pose.orientation
            self._current_orientation = (
                orientation.x, orientation.y, orientation.z, orientation.w)
            linear = message.twist.linear
            angular = message.twist.angular
            self._linear_velocity = (linear.x, linear.y, linear.z)
            self._angular_velocity = (angular.x, angular.y, angular.z)
            self._linear_speed = math.sqrt(linear.x ** 2 + linear.y ** 2 + linear.z ** 2)
            self._angular_speed = math.sqrt(angular.x ** 2 + angular.y ** 2 + angular.z ** 2)
            self._nav_stamp = message.pose.header.stamp
            nav_sim = message.pose.header.stamp.to_sec() if message.pose.header.stamp is not None else 0.0
            self._nav_sim_time = nav_sim if nav_sim > 0.0 else self._now_sec()
            self._nav_monotonic = time.monotonic()
            self._navigation_status = message.status.status

    @staticmethod
    def _normalize_quaternion(quaternion):
        norm = math.sqrt(
            quaternion[0] * quaternion[0] + quaternion[1] * quaternion[1] +
            quaternion[2] * quaternion[2] + quaternion[3] * quaternion[3])
        if norm <= 1e-9:
            return (0.0, 0.0, 0.0, 1.0)
        inv = 1.0 / norm
        return (quaternion[0] * inv, quaternion[1] * inv, quaternion[2] * inv, quaternion[3] * inv)

    @staticmethod
    def _unit_vector(vector):
        norm = math.sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2])
        if norm <= 1e-9:
            return (0.0, 0.0, 0.0)
        inv = 1.0 / norm
        return (vector[0] * inv, vector[1] * inv, vector[2] * inv)

    @staticmethod
    def _rotate_vector(vector, quaternion):
        x, y, z, w = quaternion
        vx, vy, vz = vector
        return (
            (w * w + x * x - y * y - z * z) * vx + 2.0 * (x * y - w * z) * vy + 2.0 * (x * z + w * y) * vz,
            2.0 * (x * y + w * z) * vx + (w * w - x * x + y * y - z * z) * vy + 2.0 * (y * z - w * x) * vz,
            2.0 * (x * z - w * y) * vx + 2.0 * (y * z + w * x) * vy + (w * w - x * x - y * y + z * z) * vz,
        )

    @staticmethod
    def _vector_angle_deg(left, right):
        dot = left[0] * right[0] + left[1] * right[1] + left[2] * right[2]
        if dot > 1.0:
            dot = 1.0
        elif dot < -1.0:
            dot = -1.0
        return math.degrees(math.acos(dot))

    @staticmethod
    def _quaternion_multiply(left, right):
        x1, y1, z1, w1 = left
        x2, y2, z2, w2 = right
        return (
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        )

    @classmethod
    def _quaternion_from_vectors(cls, source, target):
        src = cls._unit_vector(source)
        dst = cls._unit_vector(target)
        dot = max(-1.0, min(1.0, src[0] * dst[0] + src[1] * dst[1] + src[2] * dst[2]))
        if dot > 0.999999:
            return (0.0, 0.0, 0.0, 1.0)
        if dot < -0.999999:
            ortho = (0.0, 1.0, 0.0) if abs(src[0]) > 0.9 else (1.0, 0.0, 0.0)
            axis = cls._unit_vector((
                src[1] * ortho[2] - src[2] * ortho[1],
                src[2] * ortho[0] - src[0] * ortho[2],
                src[0] * ortho[1] - src[1] * ortho[0],
            ))
            return (axis[0], axis[1], axis[2], 0.0)
        cross = (
            src[1] * dst[2] - src[2] * dst[1],
            src[2] * dst[0] - src[0] * dst[2],
            src[0] * dst[1] - src[1] * dst[0],
        )
        return cls._normalize_quaternion((cross[0], cross[1], cross[2], 1.0 + dot))

    @staticmethod
    def _twist_angle_deg(quaternion, axis):
        x, y, z, w = quaternion
        if w < 0.0:
            x, y, z, w = -x, -y, -z, -w
        projection = x * axis[0] + y * axis[1] + z * axis[2]
        return math.degrees(2.0 * math.atan2(projection, w))

    @classmethod
    def _marker_aimed_quaternion(cls, position, marker_position, reference_quaternion):
        """Aim body +X toward marker_position while matching reference roll."""
        ref_q = cls._normalize_quaternion(reference_quaternion)
        if marker_position is None:
            return ref_q
        view_axis = cls._unit_vector((
            marker_position[0] - position[0],
            marker_position[1] - position[1],
            marker_position[2] - position[2],
        ))
        if view_axis[0] * view_axis[0] + view_axis[1] * view_axis[1] + view_axis[2] * view_axis[2] < 1e-12:
            return ref_q
        ref_forward = cls._unit_vector(cls._rotate_vector((1.0, 0.0, 0.0), ref_q))
        aligned = cls._normalize_quaternion(
            cls._quaternion_multiply(cls._quaternion_from_vectors(ref_forward, view_axis), ref_q)
        )
        target_twist = cls._twist_angle_deg(ref_q, view_axis)
        for _ in range(4):
            roll_delta = (target_twist - cls._twist_angle_deg(aligned, view_axis) + 180.0) % 360.0 - 180.0
            if abs(roll_delta) < 1e-5:
                break
            half = math.radians(roll_delta) * 0.5
            sin_half = math.sin(half)
            q_roll = (
                view_axis[0] * sin_half,
                view_axis[1] * sin_half,
                view_axis[2] * sin_half,
                math.cos(half),
            )
            aligned = cls._normalize_quaternion(cls._quaternion_multiply(q_roll, aligned))
        return aligned

    @staticmethod
    def _band_level(value, bands):
        for threshold, level in bands:
            if value <= threshold:
                return level
        return 0

    def _compute_corner_cut_position(self, checkpoint, prev_position, next_checkpoint):
        """Shift target slightly inside the Lv3 sphere to cut corners cleanly without risking Lv2."""
        center = checkpoint['position']
        dist_bands = checkpoint.get('distance_bands') or []
        if not dist_bands or prev_position is None:
            return list(center)
        max_shift = min(self.CORNER_CUT_MAX_OFFSET, dist_bands[0][0] * self.CORNER_CUT_BAND_RATIO)
        if max_shift <= 1e-4:
            return list(center)
        v_prev = self._unit_vector((
            prev_position[0] - center[0],
            prev_position[1] - center[1],
            prev_position[2] - center[2],
        ))
        if next_checkpoint is None:
            # Final goal checkpoint: shift slightly toward approach side to finish sooner.
            shift_dir = v_prev
            shift_mag = max_shift
        else:
            next_pos = next_checkpoint['position']
            v_next = self._unit_vector((
                next_pos[0] - center[0],
                next_pos[1] - center[1],
                next_pos[2] - center[2],
            ))
            bx = v_prev[0] + v_next[0]
            by = v_prev[1] + v_next[1]
            bz = v_prev[2] + v_next[2]
            bnorm = math.sqrt(bx * bx + by * by + bz * bz)
            if bnorm < 0.20:
                return list(center)
            shift_dir = (bx / bnorm, by / bnorm, bz / bnorm)
            # Scale shift smoothly with turn sharpness (bnorm in [0.2, 2.0]).
            shift_mag = max_shift * min(1.0, bnorm * 0.70)
        return [
            center[0] + shift_dir[0] * shift_mag,
            center[1] + shift_dir[1] * shift_mag,
            center[2] + shift_dir[2] * shift_mag,
        ]

    def _compute_exit_glide_position(self, checkpoint, next_checkpoint):
        """During the 1 s judge window, glide toward the exit side of the Lv3 sphere (0.055 m)."""
        center = checkpoint['position']
        if next_checkpoint is None:
            return list(center)
        dist_bands = checkpoint.get('distance_bands') or []
        max_glide = min(
            self.EXIT_GLIDE_OFFSET,
            dist_bands[0][0] * self.EXIT_GLIDE_BAND_RATIO if dist_bands else self.EXIT_GLIDE_OFFSET,
        )
        if max_glide <= 1e-4:
            return list(center)
        next_pos = next_checkpoint['position']
        u_next = self._unit_vector((
            next_pos[0] - center[0],
            next_pos[1] - center[1],
            next_pos[2] - center[2],
        ))
        return [
            center[0] + u_next[0] * max_glide,
            center[1] + u_next[1] * max_glide,
            center[2] + u_next[2] * max_glide,
        ]

    def _estimate_checkpoint_score(self, checkpoint):
        """Mirror the local judge's position, camera-centering and roll checks."""
        with self._state_lock:
            position = self._current_position
            quaternion = self._current_orientation
        if position is None or quaternion is None:
            return None
        quaternion = self._normalize_quaternion(quaternion)

        position_error = math.sqrt(sum(
            (position[axis] - checkpoint['position'][axis]) ** 2 for axis in range(3)))
        measurements = [('position', position_error, checkpoint['distance_bands'])]
        if checkpoint['marker_position'] is not None and self._sim_mode != 'beginners':
            view_axis = self._unit_vector((
                checkpoint['marker_position'][0] - position[0],
                checkpoint['marker_position'][1] - position[1],
                checkpoint['marker_position'][2] - position[2],
            ))
            camera_forward = self._unit_vector(self._rotate_vector((1.0, 0.0, 0.0), quaternion))
            centering = self._vector_angle_deg(camera_forward, view_axis)
            measurements.append(('centering', centering, checkpoint['centering_bands']))
            if checkpoint['roll_bands']:
                actual_roll = self._twist_angle_deg(quaternion, view_axis)
                target_roll = self._twist_angle_deg(checkpoint['quaternion'], view_axis)
                roll_error = abs((actual_roll - target_roll + 180.0) % 360.0 - 180.0)
                measurements.append(('roll', roll_error, checkpoint['roll_bands']))

        measured = [(name, value, bands, self._band_level(value, bands))
                    for name, value, bands in measurements if bands]
        if not measured:
            return None
        levels = [item[3] for item in measured]
        best_level = min(max(level for _, level in item[2]) for item in measured)
        return {
            'level': 0 if any(level == 0 for level in levels) else min(levels),
            'best_level': best_level,
            'criteria': {name: {'error': value, 'level': level, 'bands': bands}
                         for name, value, bands, level in measured},
        }

    @staticmethod
    def _distance_between(left_position, right_position):
        dx = left_position[0] - right_position[0]
        dy = left_position[1] - right_position[1]
        dz = left_position[2] - right_position[2]
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    @classmethod
    def _max_fan_force(cls, fx, fy, fz, tx, ty, tz):
        """Unrolled 8-fan allocator matching fsm /fan/Wp, /fan/Wm with common-mode subtraction."""
        if fx >= 0.0:
            a = fx * 0.3315
            o0 = o1 = o2 = o3 = 0.0
            o4 = o5 = o6 = o7 = a
        else:
            a = -fx * 0.3315
            o0 = o1 = o2 = o3 = a
            o4 = o5 = o6 = o7 = 0.0
        if fy >= 0.0:
            a = fy * 0.6027
            o1 += a
            o2 += a
            o6 += a
            o7 += a
        else:
            a = -fy * 0.6027
            o0 += a
            o3 += a
            o4 += a
            o5 += a
        if fz >= 0.0:
            a = fz * 0.4911
            o2 += a
            o3 += a
            o4 += a
            o7 += a
        else:
            a = -fz * 0.4911
            o0 += a
            o1 += a
            o5 += a
            o6 += a
        if tx >= 0.0:
            a = tx * 19.8198
            o1 += a
            o3 += a
            o4 += a
            o6 += a
        else:
            a = -tx * 19.8198
            o0 += a
            o2 += a
            o5 += a
            o7 += a
        if ty >= 0.0:
            a = ty * 13.1935
            o2 += a
            o3 += a
            o5 += a
            o6 += a
        else:
            a = -ty * 13.1935
            o0 += a
            o1 += a
            o4 += a
            o7 += a
        if tz >= 0.0:
            a = tz * 7.3257
            o0 += a
            o3 += a
            o6 += a
            o7 += a
        else:
            a = -tz * 7.3257
            o1 += a
            o2 += a
            o4 += a
            o5 += a
        mn = o0
        if o1 < mn: mn = o1
        if o2 < mn: mn = o2
        if o3 < mn: mn = o3
        if o4 < mn: mn = o4
        if o5 < mn: mn = o5
        if o6 < mn: mn = o6
        if o7 < mn: mn = o7
        mx = o0
        if o1 > mx: mx = o1
        if o2 > mx: mx = o2
        if o3 > mx: mx = o3
        if o4 > mx: mx = o4
        if o5 > mx: mx = o5
        if o6 > mx: mx = o6
        if o7 > mx: mx = o7
        return mx - mn

    @classmethod
    def _fan_forces(cls, force_body, torque_body):
        wrench = (
            force_body[0], force_body[1], force_body[2],
            torque_body[0], torque_body[1], torque_body[2],
        )
        forces = [0.0] * 8
        for k in range(6):
            mag = abs(wrench[k])
            if mag <= 0.0:
                continue
            weights = cls.FAN_WP if wrench[k] >= 0.0 else cls.FAN_WM
            for fan_idx in range(8):
                forces[fan_idx] += weights[fan_idx][k] * mag
        min_f = min(forces)
        if min_f > 0.0:
            forces = [val - min_f for val in forces]
        return forces

    @classmethod
    def _available_axis_force(cls, dir_body, torque_body, headroom_scale=1.0):
        tx = torque_body[0] * headroom_scale
        ty = torque_body[1] * headroom_scale
        tz = torque_body[2] * headroom_scale
        lim = cls.WRENCH_FAN_TOTAL_LIMIT
        if cls._max_fan_force(0.0, 0.0, 0.0, tx, ty, tz) >= lim:
            return 0.01
        dx, dy, dz = dir_body
        lo = 0.0
        hi = 0.19
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            if cls._max_fan_force(dx * mid, dy * mid, dz * mid, tx, ty, tz) <= lim:
                lo = mid
            else:
                hi = mid
        return max(0.01, lo)

    @classmethod
    def _scale_force_for_fan_limit(cls, force_body, torque_body):
        fx, fy, fz = force_body
        tx, ty, tz = torque_body
        lim = cls.WRENCH_FAN_TOTAL_LIMIT
        if cls._max_fan_force(fx, fy, fz, tx, ty, tz) <= lim:
            return (fx, fy, fz)
        if cls._max_fan_force(0.0, 0.0, 0.0, tx, ty, tz) >= lim:
            return (0.0, 0.0, 0.0)
        lo = 0.0
        hi = 1.0
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            if cls._max_fan_force(fx * mid, fy * mid, fz * mid, tx, ty, tz) <= lim:
                lo = mid
            else:
                hi = mid
        return (fx * lo, fy * lo, fz * lo)

    @classmethod
    def _max_axis_torque(cls, axis_body):
        max_t = cls._max_fan_force(0.0, 0.0, 0.0, axis_body[0], axis_body[1], axis_body[2])
        return 0.026 / max_t if max_t > 1e-9 else 0.005

    @classmethod
    def _pose_leg_time(cls, left_position, left_orientation, right_position, right_orientation,
                       use_wrench=None):
        """Smooth shortest-sweep leg cost: prefers short hops and small attitude turns."""
        if use_wrench is None:
            use_wrench = cls.USE_WRENCH_CONTROL
        dx = right_position[0] - left_position[0]
        dy = right_position[1] - left_position[1]
        dz = right_position[2] - left_position[2]
        distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        dot = abs(sum(left_orientation[index] * right_orientation[index]
                      for index in range(4)))
        angle = 2.0 * math.acos(min(1.0, dot))
        if use_wrench:
            if distance <= cls.TRANS_SKIP_THRESHOLD:
                trans_time = 0.0
            elif distance <= cls.TRANS_CRUISE_DIST:
                trans_time = 2.0 * math.sqrt(distance / cls.TRANS_ACCEL_EFF)
            else:
                trans_time = (
                    2.0 * math.sqrt(cls.TRANS_CRUISE_DIST / cls.TRANS_ACCEL_EFF) +
                    (distance - cls.TRANS_CRUISE_DIST) / cls.TRANS_CRUISE_SPEED
                )
            if angle <= cls.ROT_SKIP_THRESHOLD:
                rot_time = 0.0
            elif angle <= cls.ROT_CRUISE_ANGLE:
                rot_time = 2.0 * math.sqrt(angle / cls.ROT_ACCEL_EFF)
            else:
                rot_time = (
                    2.0 * math.sqrt(cls.ROT_CRUISE_ANGLE / cls.ROT_ACCEL_EFF) +
                    (angle - cls.ROT_CRUISE_ANGLE) / cls.ROT_CRUISE_SPEED
                )
            # Mild rotation tie-break rewards keeping same-wall checkpoints grouped together.
            return max(trans_time, rot_time) + cls.ROT_TIEBREAK_WEIGHT * angle + cls.ROUTE_SETTLE_TIME
        if distance <= cls.TRANS_SKIP_THRESHOLD:
            trans_time = 0.0
        else:
            trans_time = 4.0 + distance * 13.0
        if angle <= cls.ROT_SKIP_THRESHOLD:
            rot_time = 0.0
        else:
            rot_time = 4.2 * angle
        return max(trans_time, rot_time) + 3.5

    def _leg_time(self, left_position, left_orientation, checkpoint):
        target_orientation = self._checkpoint_route_orientation(checkpoint)
        return self._pose_leg_time(
            left_position, left_orientation,
            checkpoint['position'], target_orientation,
            use_wrench=self._wrench_runtime,
        )

    def _checkpoint_route_orientation(self, checkpoint):
        if checkpoint['marker_position'] is not None and self._sim_mode != 'beginners':
            return self._marker_aimed_quaternion(
                checkpoint['position'], checkpoint['marker_position'], checkpoint['quaternion'])
        return checkpoint['quaternion']

    def _estimate_route_time(self, checkpoints):
        with self._state_lock:
            position = self._current_position
            orientation = self._current_orientation
        if position is None:
            return float('inf')
        orientation = orientation or (0.0, 0.0, 0.0, 1.0)
        total = 0.0
        for checkpoint in checkpoints:
            total += self._leg_time(position, orientation, checkpoint)
            position = checkpoint['position']
            orientation = self._checkpoint_route_orientation(checkpoint)
        return total

    def _move_timeout_for_pose(self, target_position, target_orientation, is_goal=False):
        reserve = 3.0 if is_goal else (self.FINISH_RESERVE + self.CHECKPOINT_EVENT_RESERVE)
        max_affordable = self._remaining_time() - reserve
        if max_affordable <= 2.0:
            return 0.0
        with self._state_lock:
            position = self._current_position
            orientation = self._current_orientation
        if position is None:
            return min(self.MOVE_TIMEOUT, max_affordable)
        orientation = orientation or (0.0, 0.0, 0.0, 1.0)
        leg_est = self._pose_leg_time(
            position, orientation, target_position, target_orientation,
            use_wrench=self._wrench_runtime)
        allocation = max(self.MIN_MOVE_TIMEOUT, leg_est * self.MOVE_TIMEOUT_SCALE)
        return min(self.MOVE_TIMEOUT, max_affordable, allocation)

    @staticmethod
    def _pose_safely_inside_top_band(estimate, margin_ratio=None):
        if estimate is None or estimate['level'] < estimate['best_level']:
            return False
        if margin_ratio is None:
            return True
        for criterion in estimate['criteria'].values():
            bands = criterion['bands']
            if bands and criterion['error'] > bands[0][0] * margin_ratio:
                return False
        return True

    def _build_score_correction_target(self, checkpoint, estimate):
        """Choose a marker-aware target pose for a small score-improvement move."""
        with self._state_lock:
            position = self._current_position
        target_pos = list(checkpoint['position'])
        if position is not None and checkpoint['marker_position'] is not None and self._sim_mode != 'beginners':
            pos_info = estimate['criteria'].get('position') if estimate else None
            if (pos_info is not None and pos_info['bands'] and
                    pos_info['level'] >= estimate['best_level'] and
                    pos_info['error'] <= pos_info['bands'][0][0] * self.POSITION_LOCK_MARGIN_RATIO):
                target_pos = list(position)
        target_ori = (
            self._marker_aimed_quaternion(
                target_pos, checkpoint['marker_position'], checkpoint['quaternion'])
            if checkpoint['marker_position'] is not None and self._sim_mode != 'beginners'
            else list(checkpoint['quaternion'])
        )
        return target_pos, target_ori

    def _score_retry_is_affordable(self, checkpoint, remaining_route, estimate=None, is_goal=False):
        if estimate is None:
            estimate = self._estimate_checkpoint_score(checkpoint)
        if estimate is None or self._pose_safely_inside_top_band(estimate, self.TOP_BAND_SAFE_MARGIN_RATIO):
            return False, estimate, None, None

        for criterion in estimate['criteria'].values():
            bands = criterion['bands']
            if bands and criterion['error'] > bands[-1][0] * self.SCORE_RETRY_MARGIN_FACTOR:
                return False, estimate, None, None

        route_time = self._estimate_route_time(remaining_route)
        with self._state_lock:
            position = self._current_position
            orientation = self._current_orientation
        if position is None:
            return False, estimate, None, None
        orientation = orientation or (0.0, 0.0, 0.0, 1.0)
        corr_pos, corr_ori = self._build_score_correction_target(checkpoint, estimate)
        retry_time = max(
            self.MIN_MOVE_TIMEOUT,
            self._pose_leg_time(position, orientation, corr_pos, corr_ori),
        )
        reserve_base = 3.0 if is_goal else self.FINISH_RESERVE
        reserved = (reserve_base + self.SCORE_RETRY_SLACK +
                    (len(remaining_route) + 1) * self.CHECKPOINT_EVENT_RESERVE +
                    route_time * 1.15 + retry_time * self.MOVE_TIMEOUT_SCALE)
        return self._remaining_time() > reserved, estimate, corr_pos, corr_ori

    def _is_settled(self):
        with self._state_lock:
            linear_speed = self._linear_speed
            angular_speed = self._angular_speed
        return (linear_speed is not None and angular_speed is not None and
                linear_speed <= self.STABLE_LINEAR_SPEED and
                angular_speed <= self.STABLE_ANGULAR_SPEED)

    def _wait_until_stable(self):
        """Give residual motion a short chance to settle before scoring a pass."""
        start_sim = self._now_sec()
        max_wait = max(0.0, min(self.STABLE_WAIT_TIMEOUT, self._remaining_time() - self.FINISH_RESERVE))
        deadline = start_sim + max_wait
        wall_deadline = time.monotonic() + max(2.0, max_wait * 4.0)
        stable_since = None
        while not rospy.is_shutdown() and self._now_sec() < deadline and time.monotonic() < wall_deadline:
            stable = self._is_settled()
            now = self._now_sec()
            if stable:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= self.STABLE_HOLD_TIME:
                    return True
            else:
                stable_since = None
            time.sleep(0.03)

        rospy.logwarn('Robot did not fully settle before checkpoint evaluation; evaluating current pose')
        return False

    def _wait_for_navigation(self):
        """Wait for a usable pose before starting the scored mission clock."""
        deadline = time.monotonic() + self.NAVIGATION_STARTUP_TIMEOUT
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self._state_lock:
                ready = (self._current_position is not None and
                         self._navigation_status in self.READY_NAVIGATION_STATES)
            if ready:
                rospy.loginfo('Navigation is ready; starting mission')
                return True
            time.sleep(0.1)
        rospy.logerr('Navigation did not become ready before mission start')
        return False

    def _plan_short_route(self, checkpoints, goalpoint_id=None, log_route=True):
        """Plan the shortest smooth cycle starting at current pose and ending at Goal."""
        with self._state_lock:
            current_position = self._current_position
            current_orientation = self._current_orientation

        goal = next((item for item in checkpoints
                     if item['checkpoint_id'] == goalpoint_id), None)
        remaining = [item for item in checkpoints if item is not goal]
        if goalpoint_id is not None and goal is None:
            rospy.logwarn('Goal checkpoint %d is missing from the checkpoint list', goalpoint_id)

        if not remaining:
            route = []
        elif current_position is None:
            rospy.logwarn('Navigation pose not ready; visiting checkpoints by ID')
            route = sorted(remaining, key=lambda item: item['checkpoint_id'])
        elif len(remaining) <= self.EXACT_ROUTE_LIMIT:
            count = len(remaining)
            start_orientation = current_orientation or (0.0, 0.0, 0.0, 1.0)
            target_orientations = [self._checkpoint_route_orientation(item) for item in remaining]
            start_costs = [
                self._pose_leg_time(
                    current_position, start_orientation,
                    remaining[index]['position'], target_orientations[index],
                    use_wrench=self._wrench_runtime)
                for index in range(count)
            ]
            leg_costs = [
                [
                    self._pose_leg_time(
                        remaining[left_idx]['position'], target_orientations[left_idx],
                        remaining[right_idx]['position'], target_orientations[right_idx],
                        use_wrench=self._wrench_runtime)
                    for right_idx in range(count)
                ]
                for left_idx in range(count)
            ]
            costs = {}
            parents = {}
            for index in range(count):
                mask = 1 << index
                costs[(mask, index)] = start_costs[index]
                parents[(mask, index)] = None

            for mask in range(1, 1 << count):
                for last in range(count):
                    state = (mask, last)
                    current_cost = costs.get(state)
                    if current_cost is None:
                        continue
                    for next_index in range(count):
                        next_bit = 1 << next_index
                        if mask & next_bit:
                            continue
                        next_state = (mask | next_bit, next_index)
                        next_cost = current_cost + leg_costs[last][next_index]
                        if next_cost < costs.get(next_state, float('inf')):
                            costs[next_state] = next_cost
                            parents[next_state] = last

            full_mask = (1 << count) - 1
            goal_ori = self._checkpoint_route_orientation(goal) if goal is not None else None
            last = min(
                range(count),
                key=lambda index: costs[(full_mask, index)] + (
                    self._pose_leg_time(
                        remaining[index]['position'], target_orientations[index],
                        goal['position'], goal_ori,
                        use_wrench=self._wrench_runtime)
                    if goal is not None else 0.0))
            order = []
            mask = full_mask
            while last is not None:
                order.append(last)
                previous = parents[(mask, last)]
                mask ^= 1 << last
                last = previous
            route = [remaining[index] for index in reversed(order)]
        else:
            start_pos = current_position
            start_ori = current_orientation or (0.0, 0.0, 0.0, 1.0)
            pool = list(remaining)
            route = []
            pos, ori = start_pos, start_ori
            while pool:
                next_checkpoint = min(
                    pool,
                    key=lambda item: (
                        self._leg_time(pos, ori, item),
                        self._distance_between(pos, item['position']),
                        item['checkpoint_id'],
                    ),
                )
                route.append(next_checkpoint)
                pool.remove(next_checkpoint)
                pos = next_checkpoint['position']
                ori = self._checkpoint_route_orientation(next_checkpoint)

            def route_cost(seq):
                total = self._leg_time(start_pos, start_ori, seq[0])
                for idx in range(len(seq) - 1):
                    total += self._leg_time(
                        seq[idx]['position'], self._checkpoint_route_orientation(seq[idx]),
                        seq[idx + 1])
                if goal is not None:
                    total += self._leg_time(
                        seq[-1]['position'], self._checkpoint_route_orientation(seq[-1]), goal)
                return total

            best_cost = route_cost(route)
            improved = True
            while improved and len(route) > 2:
                improved = False
                for i in range(len(route) - 1):
                    for j in range(i + 1, len(route)):
                        candidate = route[:i] + list(reversed(route[i:j + 1])) + route[j + 1:]
                        candidate_cost = route_cost(candidate)
                        if candidate_cost + 1e-6 < best_cost:
                            route = candidate
                            best_cost = candidate_cost
                            improved = True

        if goal is not None:
            route.append(goal)

        if log_route:
            rospy.loginfo('Cycle route (%d checkpoints): %s', len(route),
                          [item['checkpoint_id'] for item in route])
        return route

    @staticmethod
    def _is_action_active_state(state):
        return state in (0, 1, 6, 7)

    def _ensure_client_idle(self, name, client, cancel_timeout):
        if not self._is_action_active_state(client.get_state()):
            return True
        rospy.logwarn('%s still has an active/pending goal; waiting for completion before issuing next', name)
        wait_limit = min(cancel_timeout, max(0.0, self._remaining_time() - self.FINISH_RESERVE))
        if wait_limit > 0.0 and client.wait_for_result(rospy.Duration(wait_limit * 0.5)):
            return True
        client.cancel_goal()
        if wait_limit > 0.0 and client.wait_for_result(rospy.Duration(wait_limit)):
            return True
        rospy.logerr('%s cancellation is still pending; cannot send overlapping goal', name)
        return False

    def _publish_wrench(self, force_body, torque_body):
        msg = WrenchStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'body'
        msg.wrench.force.x = force_body[0]
        msg.wrench.force.y = force_body[1]
        msg.wrench.force.z = force_body[2]
        msg.wrench.torque.x = torque_body[0]
        msg.wrench.torque.y = torque_body[1]
        msg.wrench.torque.z = torque_body[2]
        self._wrench_publisher.publish(msg)

    def _publish_zero_wrench(self):
        self._publish_wrench((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))

    def _ensure_wrench_standby(self):
        """Ensure ctl_only is in STAND_BY so it does not publish conflicting /ctl/wrench."""
        with self._state_lock:
            ctl_status = self._ctl_status
            nav_stamp = self._nav_stamp
        if ctl_status == CtlStatusType.STAND_BY:
            return True
        if not self._ensure_client_idle('/ctl/command', self._command_client, self.CANCEL_TIMEOUT):
            return False

        goal = CtlCommandGoal()
        goal.target.header.stamp = nav_stamp if nav_stamp is not None else rospy.Time.now()
        goal.target.header.frame_id = 'iss_body'
        goal.target.pose.orientation.w = 1.0
        goal.type.type = CtlStatusType.STAND_BY
        self._command_client.send_goal(goal)
        wait_ok = self._command_client.wait_for_result(rospy.Duration(2.5))
        if not wait_ok:
            self._command_client.cancel_goal()
            self._command_client.wait_for_result(rospy.Duration(2.0))
            with self._state_lock:
                if self._ctl_status == CtlStatusType.STAND_BY:
                    return True
            return False
        deadline = self._now_sec() + 2.5
        wall_deadline = time.monotonic() + 20.0
        while not rospy.is_shutdown() and self._now_sec() < deadline and time.monotonic() < wall_deadline:
            with self._state_lock:
                if self._ctl_status == CtlStatusType.STAND_BY:
                    time.sleep(0.04)
                    return True
            time.sleep(0.02)
        with self._state_lock:
            return self._ctl_status in (None, CtlStatusType.STAND_BY)

    def _start_hover_hold(self, target_position, target_orientation, init_int_err=None):
        """Pull cleanly toward exact checkpoint center while waiting on /event/checkpoint_passed."""
        self._stop_hover_hold()
        if not self._wrench_runtime:
            return
        with self._state_lock:
            if self._stop_requested or self._ctl_status not in (None, CtlStatusType.STAND_BY):
                return
            int_seed = list(init_int_err) if init_int_err is not None else list(self._last_hover_int_err)
        t_pos = (float(target_position[0]), float(target_position[1]), float(target_position[2]))
        t_ori = self._normalize_quaternion(target_orientation)
        self._hover_stop_event.clear()

        def _hover_loop():
            int_err = int_seed
            last_sim = self._now_sec()
            max_i = self.WRENCH_HOVER_INT_LIMIT / max(1e-6, self.WRENCH_HOVER_KI)
            try:
                while not rospy.is_shutdown() and not self._hover_stop_event.is_set():
                    now = self._now_sec()
                    step_dt = max(0.01, min(0.15, now - last_sim)) if now > last_sim else self.WRENCH_HOVER_THREAD_DT
                    last_sim = now
                    with self._state_lock:
                        stop_req = self._stop_requested
                        ctl_status = self._ctl_status
                        pos = self._current_position
                        ori = self._current_orientation
                        vel = self._linear_velocity
                        omega = self._angular_velocity
                        nav_age = (now - self._nav_sim_time) if self._nav_sim_time is not None else 999.0
                    if stop_req or ctl_status not in (None, CtlStatusType.STAND_BY):
                        break
                    if pos is None or ori is None or vel is None or omega is None or nav_age > 1.5:
                        self._publish_zero_wrench()
                        self._hover_stop_event.wait(self.WRENCH_HOVER_THREAD_DT)
                        continue
                    q_m = self._normalize_quaternion(ori)
                    q_m_conj = (-q_m[0], -q_m[1], -q_m[2], q_m[3])
                    dx = t_pos[0] - pos[0]
                    dy = t_pos[1] - pos[1]
                    dz = t_pos[2] - pos[2]
                    dist = math.sqrt(dx * dx + dy * dy + dz * dz)

                    dot_q = t_ori[0] * q_m[0] + t_ori[1] * q_m[1] + t_ori[2] * q_m[2] + t_ori[3] * q_m[3]
                    q_target = (-t_ori[0], -t_ori[1], -t_ori[2], -t_ori[3]) if dot_q < 0.0 else t_ori
                    q_target_conj = (-q_target[0], -q_target[1], -q_target[2], q_target[3])
                    qe = self._quaternion_multiply(q_target_conj, q_m)
                    if qe[3] < 0.0:
                        qe = (-qe[0], -qe[1], -qe[2], -qe[3])
                    sin_half = math.sqrt(qe[0] * qe[0] + qe[1] * qe[1] + qe[2] * qe[2])
                    theta = 2.0 * math.atan2(sin_half, qe[3])
                    if sin_half > 1e-7:
                        err_axis = (-qe[0] / sin_half, -qe[1] / sin_half, -qe[2] / sin_half)
                        alpha_avail = (
                            self._max_axis_torque(err_axis) *
                            (self.WRENCH_FAN_CLOSE_TORQUE_LIMIT / 0.026) *
                            self.WRENCH_ROT_BRAKE_SAFETY
                        ) / self.BODY_INERTIA
                        w_speed = min(
                            self.ANGULAR_MAX_SPEED,
                            math.sqrt(2.0 * alpha_avail * theta),
                            self.ANGULAR_RATE_GAIN * theta,
                        )
                        wc = (w_speed * err_axis[0], w_speed * err_axis[1], w_speed * err_axis[2])
                    else:
                        wc = (0.0, 0.0, 0.0)
                    t_scale = self.ANGULAR_TORQUE_GAIN * self.BODY_INERTIA
                    t_body = (
                        t_scale * (wc[0] - omega[0]),
                        t_scale * (wc[1] - omega[1]),
                        t_scale * (wc[2] - omega[2]),
                    )
                    max_fj_t = self._max_fan_force(0.0, 0.0, 0.0, t_body[0], t_body[1], t_body[2])
                    if max_fj_t > self.WRENCH_FAN_CLOSE_TORQUE_LIMIT:
                        ratio_t = self.WRENCH_FAN_CLOSE_TORQUE_LIMIT / max_fj_t
                        t_body = (t_body[0] * ratio_t, t_body[1] * ratio_t, t_body[2] * ratio_t)

                    if dist < self.WRENCH_HOVER_INT_DIST:
                        int_err[0] = max(-max_i, min(max_i, int_err[0] + dx * step_dt))
                        int_err[1] = max(-max_i, min(max_i, int_err[1] + dy * step_dt))
                        int_err[2] = max(-max_i, min(max_i, int_err[2] + dz * step_dt))
                    v_ref = (
                        max(-0.22, min(0.22, self.LINEAR_VELOCITY_GAIN * dx)),
                        max(-0.22, min(0.22, self.LINEAR_VELOCITY_GAIN * dy)),
                        max(-0.22, min(0.22, self.LINEAR_VELOCITY_GAIN * dz)),
                    )
                    f_world = (
                        self.LINEAR_ACCEL_GAIN * (v_ref[0] - vel[0]) * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[0],
                        self.LINEAR_ACCEL_GAIN * (v_ref[1] - vel[1]) * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[1],
                        self.LINEAR_ACCEL_GAIN * (v_ref[2] - vel[2]) * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[2],
                    )
                    f_body = self._scale_force_for_fan_limit(
                        self._rotate_vector(f_world, q_m_conj), t_body)
                    self._publish_wrench(f_body, t_body)
                    self._hover_stop_event.wait(self.WRENCH_HOVER_THREAD_DT)
            finally:
                with self._state_lock:
                    self._last_hover_int_err = list(int_err)
                self._publish_zero_wrench()

        self._hover_thread = threading.Thread(target=_hover_loop, name='krpc_hover_hold')
        self._hover_thread.daemon = True
        self._hover_thread.start()

    def _stop_hover_hold(self):
        thread = self._hover_thread
        self._hover_stop_event.set()
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=self.WRENCH_HOVER_STOP_TIMEOUT)
        self._hover_thread = None

    def _move_to_pose_wrench(self, checkpoint_id, target_position, aimed_orientation,
                             timeout, score_checkpoint=None):
        """Translate and align camera simultaneously near full fan limit on /ctl/wrench."""
        self._stop_hover_hold()
        if not self._ensure_wrench_standby():
            rospy.logwarn('Could not confirm ctl_only STAND_BY; switching to /ctl/command mode')
            self._wrench_runtime = False
            return None

        target_pos = (float(target_position[0]), float(target_position[1]), float(target_position[2]))
        # Judge always evaluates distance from the true checkpoint center.
        eval_pos = (
            (float(score_checkpoint['position'][0]),
             float(score_checkpoint['position'][1]),
             float(score_checkpoint['position'][2]))
            if score_checkpoint is not None else target_pos
        )
        q_goal_static = self._normalize_quaternion(aimed_orientation)
        pos_tol = self.WRENCH_POS_TOL
        soft_pos_limit = max(pos_tol, self.WRENCH_SOFT_POS_TOL)
        proj_pos_limit = max(pos_tol * 1.12, 0.078)
        soft_proj_limit = max(proj_pos_limit, self.WRENCH_SOFT_PROJ_TOL)
        att_tol_deg = self.WRENCH_ATT_TOL_DEG
        soft_att_tol_deg = self.WRENCH_SOFT_ANG_TOL_DEG
        marker_pos = None
        ref_q = q_goal_static
        cent_limit = None
        roll_limit = None
        soft_cent_limit = None
        soft_roll_limit = None
        if score_checkpoint is not None:
            dist_bands = score_checkpoint.get('distance_bands') or []
            if dist_bands:
                pos_tol = min(pos_tol, dist_bands[0][0] * 0.70)
                soft_pos_limit = min(soft_pos_limit, dist_bands[0][0] * 0.76)
                proj_pos_limit = min(proj_pos_limit, dist_bands[0][0] * 0.78)
                soft_proj_limit = min(soft_proj_limit, dist_bands[0][0] * 0.84)
            if self._sim_mode != 'beginners':
                marker_pos = score_checkpoint.get('marker_position')
                if score_checkpoint.get('quaternion') is not None:
                    ref_q = self._normalize_quaternion(score_checkpoint['quaternion'])
                cent_bands = score_checkpoint.get('centering_bands') or []
                roll_bands = score_checkpoint.get('roll_bands') or []
                if cent_bands:
                    att_tol_deg = min(self.WRENCH_ATT_TOL_DEG, cent_bands[0][0] * 0.72)
                    soft_att_tol_deg = min(soft_att_tol_deg, cent_bands[0][0] * 0.78)
                    cent_limit = cent_bands[0][0] * 0.70
                    soft_cent_limit = min(self.WRENCH_SOFT_CRIT_TOL_DEG, cent_bands[0][0] * 0.76)
                if roll_bands:
                    att_tol_deg = min(
                        att_tol_deg if cent_bands else self.WRENCH_ATT_TOL_DEG,
                        roll_bands[0][0] * 0.72,
                    )
                    soft_att_tol_deg = min(soft_att_tol_deg, roll_bands[0][0] * 0.78)
                    roll_limit = roll_bands[0][0] * 0.70
                    soft_roll_limit = min(self.WRENCH_SOFT_CRIT_TOL_DEG, roll_bands[0][0] * 0.76)

        rospy.loginfo(
            'Moving robot to checkpoint %d via v6 flyby /ctl/wrench (timeout=%.1f s)',
            checkpoint_id, timeout)
        start_sim = self._now_sec()
        deadline = start_sim + max(0.0, timeout)
        soft_deadline = start_sim + max(2.0, timeout * 0.72)
        wall_deadline = time.monotonic() + max(120.0, timeout * 20.0)
        stable_since = None
        soft_stable_since = None
        int_err = [0.0, 0.0, 0.0]
        v_ema = None
        last_sim = start_sim
        completed = False
        try:
            while not rospy.is_shutdown() and self._now_sec() < deadline and time.monotonic() < wall_deadline:
                now = self._now_sec()
                step_dt = max(0.01, min(0.20, now - last_sim)) if now > last_sim else self.WRENCH_CONTROL_DT
                last_sim = now
                with self._state_lock:
                    stop_requested = self._stop_requested
                    ctl_status = self._ctl_status
                    pos = self._current_position
                    ori = self._current_orientation
                    vel = self._linear_velocity
                    omega = self._angular_velocity
                    nav_age = (now - self._nav_sim_time) if self._nav_sim_time is not None else 999.0
                    wall_nav_age = (time.monotonic() - self._nav_monotonic) if self._nav_monotonic is not None else 999.0

                if stop_requested:
                    return False
                if ctl_status not in (None, CtlStatusType.STAND_BY):
                    rospy.logwarn('ctl_only left STAND_BY (status=%s); stopping /ctl/wrench', ctl_status)
                    self._publish_zero_wrench()
                    return False
                if pos is None or ori is None or vel is None or omega is None or nav_age > 1.5 or wall_nav_age > 20.0:
                    self._publish_zero_wrench()
                    time.sleep(self.WRENCH_CONTROL_DT)
                    continue

                q_m = self._normalize_quaternion(ori)
                q_m_conj = (-q_m[0], -q_m[1], -q_m[2], q_m[3])

                # Navigation error relative to corner-cut target_pos
                dx = target_pos[0] - pos[0]
                dy = target_pos[1] - pos[1]
                dz = target_pos[2] - pos[2]
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)

                # True Lv3 judge error relative to exact checkpoint center eval_pos
                edx = eval_pos[0] - pos[0]
                edy = eval_pos[1] - pos[1]
                edz = eval_pos[2] - pos[2]
                eval_dist = math.sqrt(edx * edx + edy * edy + edz * edz)

                speed_lin = math.sqrt(vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2])
                if v_ema is None:
                    v_ema = [vel[0], vel[1], vel[2]]
                else:
                    ema_a = self.WRENCH_VEL_EMA_ALPHA
                    one_m = 1.0 - ema_a
                    v_ema[0] = one_m * v_ema[0] + ema_a * vel[0]
                    v_ema[1] = one_m * v_ema[1] + ema_a * vel[1]
                    v_ema[2] = one_m * v_ema[2] + ema_a * vel[2]
                speed_ema = math.sqrt(v_ema[0] * v_ema[0] + v_ema[1] * v_ema[1] + v_ema[2] * v_ema[2])

                in_score_band = True
                in_soft_score_band = True
                if marker_pos is not None and (
                        cent_limit is not None or roll_limit is not None or
                        soft_cent_limit is not None or soft_roll_limit is not None):
                    view_axis = self._unit_vector((
                        marker_pos[0] - pos[0],
                        marker_pos[1] - pos[1],
                        marker_pos[2] - pos[2],
                    ))
                    if cent_limit is not None or soft_cent_limit is not None:
                        cam_fwd = self._unit_vector(self._rotate_vector((1.0, 0.0, 0.0), q_m))
                        cent_err = self._vector_angle_deg(cam_fwd, view_axis)
                        if cent_limit is not None and cent_err > cent_limit:
                            in_score_band = False
                        if soft_cent_limit is not None and cent_err > soft_cent_limit:
                            in_soft_score_band = False
                    if roll_limit is not None or soft_roll_limit is not None:
                        roll_err = abs(
                            (self._twist_angle_deg(q_m, view_axis) -
                             self._twist_angle_deg(ref_q, view_axis) + 180.0) % 360.0 - 180.0
                        )
                        if roll_limit is not None and roll_err > roll_limit:
                            in_score_band = False
                        if soft_roll_limit is not None and roll_err > soft_roll_limit:
                            in_soft_score_band = False

                q_goal = q_goal_static
                dot_q = (q_goal[0] * q_m[0] + q_goal[1] * q_m[1] +
                         q_goal[2] * q_m[2] + q_goal[3] * q_m[3])
                q_target = (-q_goal[0], -q_goal[1], -q_goal[2], -q_goal[3]) if dot_q < 0.0 else q_goal
                q_target_conj = (-q_target[0], -q_target[1], -q_target[2], q_target[3])
                qe = self._quaternion_multiply(q_target_conj, q_m)
                if qe[3] < 0.0:
                    qe = (-qe[0], -qe[1], -qe[2], -qe[3])
                sin_half = math.sqrt(qe[0] * qe[0] + qe[1] * qe[1] + qe[2] * qe[2])
                theta = 2.0 * math.atan2(sin_half, qe[3])
                ang_deg = math.degrees(theta)

                if dist <= 0.12:
                    torque_limit = self.WRENCH_FAN_CLOSE_TORQUE_LIMIT
                elif dist > self.WRENCH_ROT_FAR_DIST and ang_deg < 120.0:
                    torque_limit = self.WRENCH_FAN_FAR_TORQUE_LIMIT
                else:
                    torque_limit = self.WRENCH_FAN_TORQUE_LIMIT

                if sin_half > 1e-7:
                    err_axis = (-qe[0] / sin_half, -qe[1] / sin_half, -qe[2] / sin_half)
                    alpha_avail = (
                        self._max_axis_torque(err_axis) *
                        (torque_limit / 0.026) *
                        self.WRENCH_ROT_BRAKE_SAFETY
                    ) / self.BODY_INERTIA
                    w_speed = min(
                        self.ANGULAR_MAX_SPEED,
                        math.sqrt(2.0 * alpha_avail * theta),
                        self.ANGULAR_RATE_GAIN * theta,
                    )
                    wc = (w_speed * err_axis[0], w_speed * err_axis[1], w_speed * err_axis[2])
                else:
                    wc = (0.0, 0.0, 0.0)

                t_scale = self.ANGULAR_TORQUE_GAIN * self.BODY_INERTIA
                t_body = (
                    t_scale * (wc[0] - omega[0]),
                    t_scale * (wc[1] - omega[1]),
                    t_scale * (wc[2] - omega[2]),
                )
                max_fj_t = self._max_fan_force(0.0, 0.0, 0.0, t_body[0], t_body[1], t_body[2])
                if max_fj_t > torque_limit:
                    ratio_t = torque_limit / max_fj_t
                    t_body = (t_body[0] * ratio_t, t_body[1] * ratio_t, t_body[2] * ratio_t)

                overspeed_brake = False
                if dist > 1e-6:
                    dir_world = (dx / dist, dy / dist, dz / dist)
                    brake_dir_world = (-dir_world[0], -dir_world[1], -dir_world[2])
                    brake_dir_body = self._rotate_vector(brake_dir_world, q_m_conj)
                    brake_dir_target = self._rotate_vector(brake_dir_world, q_target_conj)
                    rot_far = self.WRENCH_ROT_FAR_DIST
                    rot_near = self.WRENCH_ROT_NEAR_DIST
                    rot_far_s = self.WRENCH_ROT_FAR_SCALE
                    rot_headroom_scale = (
                        rot_far_s if dist > rot_far else
                        (1.0 if dist < rot_near else 1.0 - (1.0 - rot_far_s) * (dist - rot_near) / (rot_far - rot_near))
                    )
                    avail_force = min(
                        self._available_axis_force(brake_dir_body, t_body, rot_headroom_scale),
                        self._available_axis_force(brake_dir_target, t_body, rot_headroom_scale),
                    )
                    a_brake = (avail_force * self.WRENCH_BRAKE_SAFETY) / self.BODY_MASS
                    v_along = vel[0] * dir_world[0] + vel[1] * dir_world[1] + vel[2] * dir_world[2]
                    d_eff = max(0.0, dist - self.WRENCH_NAV_DELAY_COMP * max(0.0, v_along))
                    v_speed = min(
                        self.LINEAR_MAX_SPEED,
                        math.sqrt(2.0 * a_brake * d_eff),
                        self.LINEAR_VELOCITY_GAIN * d_eff,
                    )
                    if dist < 0.28 and v_along > v_speed + 0.03:
                        overspeed_brake = True
                    v_ref = (v_speed * dir_world[0], v_speed * dir_world[1], v_speed * dir_world[2])
                else:
                    v_ref = (0.0, 0.0, 0.0)

                if dist < self.WRENCH_HOVER_INT_DIST and speed_ema < self.WRENCH_HOVER_INT_VEL:
                    max_i = self.WRENCH_HOVER_INT_LIMIT / max(1e-6, self.WRENCH_HOVER_KI)
                    int_err[0] = max(-max_i, min(max_i, int_err[0] + dx * step_dt))
                    int_err[1] = max(-max_i, min(max_i, int_err[1] + dy * step_dt))
                    int_err[2] = max(-max_i, min(max_i, int_err[2] + dz * step_dt))
                else:
                    int_err[0] *= 0.85
                    int_err[1] *= 0.85
                    int_err[2] *= 0.85

                accel_gain = (self.LINEAR_ACCEL_GAIN * 1.45
                              if (speed_lin > self.LINEAR_MAX_SPEED or overspeed_brake)
                              else self.LINEAR_ACCEL_GAIN)
                f_world = (
                    accel_gain * (v_ref[0] - vel[0]) * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[0],
                    accel_gain * (v_ref[1] - vel[1]) * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[1],
                    accel_gain * (v_ref[2] - vel[2]) * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[2],
                )
                f_body = self._scale_force_for_fan_limit(
                    self._rotate_vector(f_world, q_m_conj), t_body)

                self._publish_wrench(f_body, t_body)

                speed_ang = math.sqrt(omega[0] * omega[0] + omega[1] * omega[1] + omega[2] * omega[2])
                proj_dx = (pos[0] + v_ema[0] * self.WRENCH_NAV_DELAY_COMP) - eval_pos[0]
                proj_dy = (pos[1] + v_ema[1] * self.WRENCH_NAV_DELAY_COMP) - eval_pos[1]
                proj_dz = (pos[2] + v_ema[2] * self.WRENCH_NAV_DELAY_COMP) - eval_pos[2]
                eval_dist_proj = math.sqrt(proj_dx * proj_dx + proj_dy * proj_dy + proj_dz * proj_dz)

                # Rolling Fly-By Scan: if already inside the Lv3 sphere moving INWARD toward center
                # with camera & roll locked on the marker, trigger /event/checkpoint_passed immediately
                # without waiting to brake to a dead stop.
                if self.FLYBY_ENABLE and eval_dist <= self.FLYBY_ENTRY_DIST and ang_deg <= self.FLYBY_ATT_TOL_DEG and in_score_band and speed_ang <= self.WRENCH_OMEGA_TOL:
                    if eval_dist > 1e-5:
                        e_ux = edx / eval_dist
                        e_uy = edy / eval_dist
                        e_uz = edz / eval_dist
                        v_inward = v_ema[0] * e_ux + v_ema[1] * e_uy + v_ema[2] * e_uz
                        v_cross_sq = max(0.0, speed_ema * speed_ema - v_inward * v_inward)
                        v_cross = math.sqrt(v_cross_sq)
                    else:
                        v_inward = 0.0
                        v_cross = speed_ema
                    if (v_inward >= -0.01 and v_inward <= self.FLYBY_MAX_INWARD_SPEED and
                            v_cross <= self.FLYBY_MAX_CROSS_SPEED and eval_dist_proj <= 0.086):
                        rospy.loginfo(
                            'Checkpoint %d rolling fly-by trigger (dist=%.3f m v_in=%.3f m/s ang=%.1f deg)',
                            checkpoint_id, eval_dist, v_inward, ang_deg)
                        with self._state_lock:
                            self._last_hover_int_err = list(int_err)
                        completed = True
                        return True

                now = self._now_sec()
                if (eval_dist <= pos_tol and eval_dist_proj <= proj_pos_limit and
                        ang_deg <= att_tol_deg and in_score_band and
                        speed_ema <= self.WRENCH_VEL_TOL and speed_ang <= self.WRENCH_OMEGA_TOL):
                    if stable_since is None:
                        stable_since = now
                    elif now - stable_since >= self.WRENCH_HOLD_TIME:
                        with self._state_lock:
                            self._last_hover_int_err = list(int_err)
                        completed = True
                        return True
                else:
                    stable_since = None

                if (now >= soft_deadline and eval_dist <= soft_pos_limit and
                        eval_dist_proj <= soft_proj_limit and
                        ang_deg <= soft_att_tol_deg and in_soft_score_band and
                        speed_ema <= self.WRENCH_SOFT_VEL_TOL and
                        speed_ang <= self.WRENCH_SOFT_OMEGA_TOL):
                    if soft_stable_since is None:
                        soft_stable_since = now
                    elif now - soft_stable_since >= self.WRENCH_SOFT_HOLD_TIME:
                        rospy.loginfo('Checkpoint %d soft-settled inside scoring band (dist=%.3f m v=%.3f m/s)',
                                      checkpoint_id, eval_dist, speed_ema)
                        with self._state_lock:
                            self._last_hover_int_err = list(int_err)
                        completed = True
                        return True
                else:
                    soft_stable_since = None

                time.sleep(self.WRENCH_CONTROL_DT)

            rospy.logerr('Linear wrench movement to checkpoint %d timed out', checkpoint_id)
            return False
        finally:
            if not completed:
                self._publish_zero_wrench()

    def _move_to_pose(self, checkpoint_id, target_position, target_orientation,
                      marker_position=None, timeout=None, score_checkpoint=None, is_goal=False):
        with self._state_lock:
            if self._stop_requested or not self._command_safe:
                return False
        reserve = 3.0 if is_goal else self.FINISH_RESERVE
        timeout = min(self.MOVE_TIMEOUT,
                      timeout if timeout is not None else self.MOVE_TIMEOUT,
                      self._remaining_time() - reserve)
        if timeout <= 0.0:
            return False

        aimed_orientation = (
            self._marker_aimed_quaternion(target_position, marker_position, target_orientation)
            if self._sim_mode != 'beginners' and marker_position is not None
            else self._normalize_quaternion(target_orientation)
        )

        if self._wrench_runtime:
            wrench_result = self._move_to_pose_wrench(
                checkpoint_id, target_position, aimed_orientation,
                timeout, score_checkpoint=score_checkpoint)
            if wrench_result is not None:
                return wrench_result

        self._stop_hover_hold()
        if not self._wait_for_server('/ctl/command', self._command_client.wait_for_server,
                                     reserve=reserve,
                                     max_wait=self.CHECKPOINT_EVENT_RESERVE):
            return False
        if not self._ensure_client_idle('/ctl/command', self._command_client, self.CANCEL_TIMEOUT):
            with self._state_lock:
                self._command_safe = False
            return False

        with self._state_lock:
            nav_stamp = self._nav_stamp
        target = PoseStamped()
        target.header.stamp = nav_stamp if nav_stamp is not None else rospy.Time.now()
        target.header.frame_id = 'iss_body'
        target.pose.position.x, target.pose.position.y, target.pose.position.z = target_position
        (target.pose.orientation.x, target.pose.orientation.y,
         target.pose.orientation.z, target.pose.orientation.w) = aimed_orientation
        with self._state_lock:
            if self._stop_requested:
                return False
            current = self._current_orientation
            if current is not None and sum(current[i] * aimed_orientation[i]
                                           for i in range(4)) < 0.0:
                target.pose.orientation.x *= -1.0
                target.pose.orientation.y *= -1.0
                target.pose.orientation.z *= -1.0
                target.pose.orientation.w *= -1.0
            self._action_active = True
            self._command_safe = False

        goal = CtlCommandGoal()
        goal.target = target
        goal.type.type = CtlStatusType.MOVE_TO_ABSOLUTE_TARGET
        rospy.loginfo('Moving robot to checkpoint %d via /ctl/command (timeout=%.1f s)',
                      checkpoint_id, timeout)
        self._command_client.send_goal(goal)
        timeout = min(self.MOVE_TIMEOUT, timeout,
                      self._remaining_time() - self.FINISH_RESERVE)
        try:
            with self._state_lock:
                stop_requested = self._stop_requested
            if stop_requested or timeout <= 0.0 or not self._command_client.wait_for_result(
                    rospy.Duration(timeout)):
                rospy.logerr('Movement to checkpoint %d timed out or was stopped', checkpoint_id)
                self._command_client.cancel_goal()
                cancel_timeout = min(self.CANCEL_TIMEOUT,
                                     max(0.0, self._remaining_time() - self.FINISH_RESERVE))
                cancelled = (cancel_timeout > 0.0 and self._command_client.wait_for_result(
                    rospy.Duration(cancel_timeout)))
                with self._state_lock:
                    self._command_safe = cancelled
                if not cancelled:
                    rospy.logerr('Movement cancellation is still pending; stopping route attempts')
                return False
            with self._state_lock:
                self._command_safe = True
            result = self._command_client.get_result()
            success = result is not None and result.type == CtlCommandResult.TERMINATE_SUCCESS
            if not success:
                rospy.logerr('Controller did not reach checkpoint %d successfully (result=%s)',
                             checkpoint_id, result.type if result is not None else None)
            return success
        finally:
            with self._state_lock:
                self._action_active = False

    def _move_to_checkpoint(self, checkpoint, timeout=None, is_goal=False, target_position=None):
        return self._move_to_pose(
            checkpoint['checkpoint_id'],
            target_position if target_position is not None else checkpoint['position'],
            checkpoint['quaternion'],
            marker_position=checkpoint.get('marker_position'),
            timeout=timeout,
            score_checkpoint=checkpoint,
            is_goal=is_goal,
        )

    def _notify_checkpoint_passed(self, checkpoint_id):
        with self._state_lock:
            if self._stop_requested or not self._checkpoint_safe:
                return False
        if not self._wait_for_server('/event/checkpoint_passed', self._checkpoint_client.wait_for_server,
                                     reserve=self.FINISH_RESERVE,
                                     max_wait=self.CHECKPOINT_EVENT_RESERVE):
            return False
        if not self._ensure_client_idle(
                '/event/checkpoint_passed', self._checkpoint_client, self.CHECKPOINT_CANCEL_TIMEOUT):
            with self._state_lock:
                self._checkpoint_safe = False
            return False
        goal = CheckpointPassedGoal(checkpoint_id=checkpoint_id)
        with self._state_lock:
            self._checkpoint_safe = False
        self._checkpoint_client.send_goal(goal)
        timeout = min(self.CHECKPOINT_TIMEOUT,
                      max(0.0, self._remaining_time() - self.FINISH_RESERVE))
        if timeout <= 0.0 or not self._checkpoint_client.wait_for_result(rospy.Duration(timeout)):
            rospy.logerr('Checkpoint evaluation timed out for checkpoint %d', checkpoint_id)
            self._checkpoint_client.cancel_goal()
            cancel_timeout = min(self.CHECKPOINT_CANCEL_TIMEOUT,
                                 max(0.0, self._remaining_time() - self.FINISH_RESERVE))
            cancelled = (cancel_timeout > 0.0 and self._checkpoint_client.wait_for_result(
                rospy.Duration(cancel_timeout)))
            with self._state_lock:
                self._checkpoint_safe = cancelled
            return False
        with self._state_lock:
            self._checkpoint_safe = True
        result = self._checkpoint_client.get_result()
        if result is None:
            rospy.logerr('Checkpoint %d returned no result', checkpoint_id)
            return False
        rospy.loginfo('Checkpoint %d event accepted=%s message=%s',
                      checkpoint_id, result.success, result.message)
        return True

    def _run_mission(self):
        if not self._wait_for_navigation():
            raise RuntimeError('navigation is not ready')
        if not self._wait_for_server('/ctl/command', self._command_client.wait_for_server,
                                     reserve=self.FINISH_RESERVE):
            raise RuntimeError('movement controller is unavailable')
        if not self._wait_for_server('/event/checkpoint_passed',
                                     self._checkpoint_client.wait_for_server,
                                     reserve=self.FINISH_RESERVE):
            raise RuntimeError('checkpoint evaluator is unavailable')

        self._mission_started_at = self._now_sec()
        if not self._notify_mission_start():
            raise RuntimeError('mission start was rejected')

        checkpoints = self._get_checkpoint_targets()
        if self._wrench_runtime and not self._ensure_wrench_standby():
            rospy.logwarn('Could not confirm ctl_only STAND_BY during pre-flight; switching to /ctl/command mode')
            self._wrench_runtime = False

        rospy.loginfo('Upgraded v6 (No-Overshoot Fly-By): Route estimate=%.1f s wrench=%s v_max=%.2f w_max=%.2f '
                      'brake_s=%.2f delay_c=%.2f fan_lim=%.4f dt=%.3f ki=%.2f hold=%.2f s; '
                      'pos_tol=%.3f att_tol=%.1f corner_cut=%.3f; retries move=%d score=%d',
                      self._estimate_route_time(checkpoints), self._wrench_runtime,
                      self.LINEAR_MAX_SPEED, self.ANGULAR_MAX_SPEED,
                      self.WRENCH_BRAKE_SAFETY, self.WRENCH_NAV_DELAY_COMP,
                      self.WRENCH_FAN_TOTAL_LIMIT, self.WRENCH_CONTROL_DT,
                      self.WRENCH_HOVER_KI, self.WRENCH_HOLD_TIME,
                      self.WRENCH_POS_TOL, self.WRENCH_ATT_TOL_DEG,
                      self.CORNER_CUT_MAX_OFFSET,
                      self.MAX_MOVE_RETRIES, self.MAX_SCORE_CORRECTIONS)

        pending = list(checkpoints)
        attempted = []
        evaluated = set()
        failed = []

        while pending and not rospy.is_shutdown():
            with self._state_lock:
                if self._stop_requested:
                    self._stop_hover_hold()
                    return False

            if self._remaining_time() <= 2.5:
                rospy.logerr('Mission time is nearly exhausted; remaining checkpoints cannot be reached')
                failed.extend(item['checkpoint_id'] for item in pending
                              if item['checkpoint_id'] not in failed)
                break

            checkpoint = pending[0]
            remaining_after = pending[1:]
            checkpoint_id = checkpoint['checkpoint_id']

            if (len(pending) >= 2 and self._goalpoint_id is not None and
                    pending[-1]['checkpoint_id'] == self._goalpoint_id):
                goal_candidate = pending[-1]
                with self._state_lock:
                    curr_pos = self._current_position
                    curr_ori = self._current_orientation
                if curr_pos is not None:
                    curr_ori = curr_ori or (0.0, 0.0, 0.0, 1.0)
                    avail = (self._remaining_time() - self.FINISH_RESERVE -
                             self.CHECKPOINT_EVENT_RESERVE)
                    t_next = self._leg_time(curr_pos, curr_ori, checkpoint)
                    t_next_to_goal = self._leg_time(
                        checkpoint['position'], self._checkpoint_route_orientation(checkpoint),
                        goal_candidate)
                    t_direct_goal = self._leg_time(curr_pos, curr_ori, goal_candidate)
                    if (avail < t_next + t_next_to_goal * 0.85 + self.CHECKPOINT_EVENT_RESERVE and
                            t_direct_goal <= avail * 1.15 and
                            t_direct_goal < t_next + t_next_to_goal * 0.85):
                        rospy.logwarn(
                            'Time budget tight (%.1f s avail); skipping intermediate %s to reach final checkpoint %d',
                            avail, [item['checkpoint_id'] for item in pending[:-1]],
                            goal_candidate['checkpoint_id'])
                        failed.extend(item['checkpoint_id'] for item in pending[:-1]
                                      if item['checkpoint_id'] not in failed)
                        pending = [goal_candidate]
                        checkpoint = pending[0]
                        remaining_after = []
                        checkpoint_id = checkpoint['checkpoint_id']

            is_goal_last = (not remaining_after and self._goalpoint_id is not None and
                            checkpoint_id == self._goalpoint_id)
            with self._state_lock:
                start_leg_pos = self._current_position
            next_cp = remaining_after[0] if remaining_after else None
            nav_target_pos = self._compute_corner_cut_position(
                checkpoint, start_leg_pos, next_cp)
            nav_target_ori = (
                self._marker_aimed_quaternion(
                    nav_target_pos, checkpoint['marker_position'], checkpoint['quaternion'])
                if checkpoint['marker_position'] is not None and self._sim_mode != 'beginners'
                else checkpoint['quaternion']
            )
            move_timeout = self._move_timeout_for_pose(
                nav_target_pos, nav_target_ori, is_goal=is_goal_last)
            if move_timeout <= 0.0:
                rospy.logerr('No movement budget remains for checkpoint %d', checkpoint_id)
                failed.extend(item['checkpoint_id'] for item in pending
                              if item['checkpoint_id'] not in failed)
                break

            attempted.append(checkpoint_id)
            pending.pop(0)
            leg_started_at = self._now_sec()
            movement_ok = self._move_to_checkpoint(
                checkpoint, move_timeout, is_goal=is_goal_last, target_position=nav_target_pos)
            rospy.loginfo('Leg to %d took %.1f s (ok=%s timeout=%.1f)',
                          checkpoint_id, self._now_sec() - leg_started_at,
                          movement_ok, move_timeout)

            estimate = None
            if not movement_ok:
                rospy.logwarn('First movement attempt failed for checkpoint %d', checkpoint_id)
                with self._state_lock:
                    command_safe = self._command_safe
                if not command_safe:
                    failed.append(checkpoint_id)
                    failed.extend(item['checkpoint_id'] for item in pending
                                  if item['checkpoint_id'] not in failed)
                    break

                self._wait_until_stable()
                estimate = self._estimate_checkpoint_score(checkpoint)
                already_top_band = self._pose_safely_inside_top_band(
                    estimate, self.TOP_BAND_SAFE_MARGIN_RATIO)
                if not already_top_band:
                    next_route_time = self._estimate_route_time(remaining_after)
                    retry_reserve = (
                        (3.0 if is_goal_last else self.FINISH_RESERVE) + self.SCORE_RETRY_SLACK +
                        (len(remaining_after) + 1) * self.CHECKPOINT_EVENT_RESERVE +
                        next_route_time * 1.10
                    )
                    if (self.MAX_MOVE_RETRIES > 0 and
                            self._remaining_time() > retry_reserve + self.MIN_MOVE_TIMEOUT):
                        with self._state_lock:
                            current_position = self._current_position
                            current_orientation = self._current_orientation
                        retry_estimate = (
                            self._leg_time(current_position,
                                           current_orientation or (0.0, 0.0, 0.0, 1.0),
                                           checkpoint)
                            if current_position is not None else self.MIN_MOVE_TIMEOUT
                        )
                        retry_budget = self._remaining_time() - retry_reserve
                        retry_timeout = min(
                            self.MOVE_TIMEOUT, retry_budget,
                            max(self.MIN_MOVE_TIMEOUT, retry_estimate * self.MOVE_TIMEOUT_SCALE),
                        )
                        retry_started = self._now_sec()
                        # On retry, aim directly at the exact checkpoint center for maximum margin.
                        movement_ok = self._move_to_checkpoint(
                            checkpoint, retry_timeout, is_goal=is_goal_last)
                        rospy.loginfo('Retry leg to %d took %.1f s (ok=%s timeout=%.1f)',
                                      checkpoint_id, self._now_sec() - retry_started,
                                      movement_ok, retry_timeout)
                        with self._state_lock:
                            command_safe = self._command_safe
                        if not command_safe:
                            failed.append(checkpoint_id)
                            failed.extend(item['checkpoint_id'] for item in pending
                                          if item['checkpoint_id'] not in failed)
                            break

                self._wait_until_stable()
                estimate = self._estimate_checkpoint_score(checkpoint)
                if not movement_ok and (estimate is None or estimate['level'] == 0):
                    rospy.logerr('Could not reach checkpoint %d; skipping safely', checkpoint_id)
                    failed.append(checkpoint_id)
                    if len(pending) > 1:
                        goal_id = (
                            self._goalpoint_id
                            if (self._goalpoint_id is not None and
                                any(item['checkpoint_id'] == self._goalpoint_id for item in pending))
                            else None
                        )
                        pending = self._plan_short_route(pending, goalpoint_id=goal_id)
                    continue
                if not movement_ok and estimate is not None and estimate['level'] > 0:
                    rospy.logwarn('Checkpoint %d move ended incomplete, but pose is already in scoring band level=%d/%d',
                                  checkpoint_id, estimate['level'], estimate['best_level'])
            else:
                if not self._wrench_runtime:
                    self._wait_until_stable()
                estimate = self._estimate_checkpoint_score(checkpoint)

            if estimate is not None:
                rospy.loginfo('Checkpoint %d estimated level=%d/%d criteria=%s',
                              checkpoint_id, estimate['level'], estimate['best_level'],
                              estimate['criteria'])

            score_retry_used = 0
            affordable, estimate, corr_pos, corr_ori = self._score_retry_is_affordable(
                checkpoint, remaining_after, estimate, is_goal=is_goal_last)
            if score_retry_used < self.MAX_SCORE_CORRECTIONS and affordable:
                correction_timeout = self._move_timeout_for_pose(
                    corr_pos, corr_ori, is_goal=is_goal_last)
                if correction_timeout > 0.0:
                    rospy.loginfo('Score correction for checkpoint %d: micro-adjusting toward marker (timeout=%.1f s)',
                                  checkpoint_id, correction_timeout)
                    if self._move_to_pose(
                            checkpoint_id, corr_pos, corr_ori,
                            marker_position=checkpoint.get('marker_position'),
                            timeout=correction_timeout,
                            score_checkpoint=checkpoint,
                            is_goal=is_goal_last):
                        score_retry_used += 1
                        if not self._wrench_runtime:
                            self._wait_until_stable()
                        estimate = self._estimate_checkpoint_score(checkpoint)
                        if estimate is not None:
                            rospy.loginfo('Checkpoint %d after correction estimated level=%d/%d criteria=%s',
                                          checkpoint_id, estimate['level'], estimate['best_level'],
                                          estimate['criteria'])
                    else:
                        rospy.logwarn('Score correction move failed for checkpoint %d', checkpoint_id)
                        with self._state_lock:
                            command_safe = self._command_safe
                        if not command_safe:
                            failed.append(checkpoint_id)
                            failed.extend(item['checkpoint_id'] for item in pending
                                          if item['checkpoint_id'] not in failed)
                            break
                        self._wait_until_stable()
                        estimate = self._estimate_checkpoint_score(checkpoint)

            if checkpoint_id not in evaluated:
                evaluated.add(checkpoint_id)
                glide_pos = self._compute_exit_glide_position(checkpoint, next_cp)
                hold_ori = (
                    self._marker_aimed_quaternion(
                        glide_pos, checkpoint['marker_position'], checkpoint['quaternion'])
                    if checkpoint['marker_position'] is not None and self._sim_mode != 'beginners'
                    else checkpoint['quaternion']
                )
                # Active hover-hold glides smoothly across the Lv3 sphere toward the next checkpoint
                # while keeping camera + roll locked on the current marker during the 1 s judge check.
                self._start_hover_hold(glide_pos, hold_ori)
                try:
                    ok_event = self._notify_checkpoint_passed(checkpoint_id)
                finally:
                    self._stop_hover_hold()
                if not ok_event:
                    rospy.logerr('Could not submit checkpoint %d result; continuing route', checkpoint_id)
                    failed.append(checkpoint_id)
                    with self._state_lock:
                        checkpoint_safe = self._checkpoint_safe
                    if not checkpoint_safe:
                        failed.extend(item['checkpoint_id'] for item in pending
                                      if item['checkpoint_id'] not in failed)
                        break

        self._stop_hover_hold()
        rospy.loginfo('Checkpoint attempts complete: attempted=%d evaluated=%d failed=%s',
                      len(attempted), len(evaluated), failed)

        if rospy.is_shutdown():
            return False
        with self._state_lock:
            if self._stop_requested:
                return False
        return self._notify_mission_finished()

    def _callback_start(self, msg):
        with self._state_lock:
            if self._started:
                rospy.logwarn('Start request already handled')
                return
            self._started = True

        rospy.loginfo('Starting mission: %s', msg)
        try:
            if not self._run_mission():
                rospy.logerr('Mission did not finish successfully')
        except Exception as exc:
            self._stop_hover_hold()
            self._publish_zero_wrench()
            rospy.logerr('Mission stopped: %s', exc)

    def _stop_processing(self, request):
        try:
            with self._state_lock:
                action_active = self._action_active
                self._stop_requested = True
            self._stop_hover_hold()
            self._publish_zero_wrench()
            if action_active or self._is_action_active_state(self._command_client.get_state()):
                self._command_client.cancel_goal()
                self._command_client.wait_for_result(rospy.Duration(self.STOP_CANCEL_WAIT))
            if self._is_action_active_state(self._checkpoint_client.get_state()):
                self._checkpoint_client.cancel_goal()
                self._checkpoint_client.wait_for_result(rospy.Duration(self.STOP_CANCEL_WAIT))
            rospy.loginfo('Stopped user mission processing')
            return StopProcessingUserNodeResponse(
                result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('Could not stop mission processing: %s', exc)
            return StopProcessingUserNodeResponse(
                result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()