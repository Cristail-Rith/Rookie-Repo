#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Run the Kibo-RPC mission by visiting each checkpoint in the mission data."""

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
    FAN_MAX_THRUST = 0.07
    WRENCH_FAN_TOTAL_LIMIT = 0.0598
    WRENCH_FAN_FAR_TORQUE_LIMIT = 0.018
    WRENCH_FAN_TORQUE_LIMIT = 0.022
    WRENCH_FAN_CLOSE_TORQUE_LIMIT = 0.045
    WRENCH_FAN_ROT_BOOST_TORQUE_LIMIT = 0.050
    WRENCH_FAN_BRAKE_TORQUE_LIMIT = 0.026
    WRENCH_CONTROL_DT = 0.02
    LINEAR_MAX_SPEED = 1.00
    WRENCH_LINEAR_NEAR_MAX_SPEED = 0.82
    LINEAR_VELOCITY_GAIN = 9.60
    LINEAR_ACCEL_GAIN = 13.80
    LINEAR_BRAKE_ACCEL_GAIN = 15.50
    WRENCH_FAR_BOOST_NEAR_DIST = 0.78
    WRENCH_FAR_BOOST_FAR_DIST = 1.65
    WRENCH_FAR_ACCEL_GAIN_BOOST = 7.50
    WRENCH_FAR_BRAKE_SAFETY_BOOST = 0.0
    WRENCH_FAR_DELAY_RELAX = 0.0
    WRENCH_FAR_LPF_BOOST = 0.26
    WRENCH_FAR_SLEW_BOOST = 1.50
    WRENCH_BRAKE_SAFETY = 0.985
    WRENCH_ROT_BRAKE_SAFETY = 1.00
    WRENCH_NAV_DELAY_COMP = 0.010
    WRENCH_ROT_NAV_DELAY_COMP = 0.188
    ANGULAR_MAX_SPEED = 1.40
    ANGULAR_RATE_GAIN = 3.30
    ANGULAR_TORQUE_GAIN = 5.80
    WRENCH_ROT_LAG_COMP = 0.122
    WRENCH_ROT_ALPHA_FACTOR = 1.05
    WRENCH_POS_TOL = 0.068
    WRENCH_ATT_TOL_DEG = 6.0
    WRENCH_VEL_TOL = 0.080
    WRENCH_OMEGA_TOL = 0.220
    WRENCH_FAST_VEL_TOL = 0.080
    WRENCH_HOLD_TIME = 0.15
    WRENCH_FAST_HOLD_TIME = 0.15
    WRENCH_ROT_FAR_DIST = 0.85
    WRENCH_ROT_NEAR_DIST = 0.35
    WRENCH_ROT_FAR_SCALE = 0.06
    WRENCH_VEL_EMA_ALPHA = 0.34
    WRENCH_FORCE_LPF_ACCEL = 0.65
    WRENCH_FORCE_LPF_BRAKE = 0.76
    WRENCH_FORCE_SLEW_ACCEL = 3.50
    WRENCH_FORCE_SLEW_BRAKE = 2.65
    WRENCH_TORQUE_SLEW = 0.050
    WRENCH_CLOSE_TORQUE_SLEW = 0.060
    WRENCH_START_RAMP_TIME = 0.0
    WRENCH_TERM_GAIN_DIST = 0.045
    WRENCH_TERM_ACCEL_GAIN = 2.90
    WRENCH_AVAIL_UP_ALPHA = 0.18
    WRENCH_HOVER_KI = 0.80
    WRENCH_HOVER_INT_DIST = 0.22
    WRENCH_HOVER_INT_VEL = 0.085
    WRENCH_HOVER_INT_LIMIT = 0.020
    WRENCH_SOFT_POS_TOL = 0.055
    WRENCH_SOFT_PROJ_TOL = 0.080
    WRENCH_SOFT_ANG_TOL_DEG = 7.1
    WRENCH_SOFT_CRIT_TOL_DEG = 6.9
    WRENCH_SOFT_VEL_TOL = 0.015
    WRENCH_SOFT_OMEGA_TOL = 0.092
    WRENCH_SOFT_HOLD_TIME = 1.03
    # Loose band that arms the hold timer early; completion still requires strict gates.
    WRENCH_BAND_POS_FACTOR = 0.90
    WRENCH_BAND_ATT_FACTOR = 0.90
    WRENCH_BAND_ATT_DEG_CAP = 9.0
    WRENCH_BAND_VEL_TOL = 0.20
    WRENCH_BAND_OMEGA_TOL = 0.30
    WRENCH_BAND_STRICT_MIN_HOLD = 0.15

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
    FINISH_RESERVE = 6.0
    CHECKPOINT_EVENT_RESERVE = 2.0
    MOVE_TIMEOUT_SCALE = 1.45
    MIN_MOVE_TIMEOUT = 13.0
    MAX_MOVE_RETRIES = 1
    MAX_SCORE_CORRECTIONS = 1
    SCORE_RETRY_SLACK = 3.0
    SCORE_RETRY_MARGIN_FACTOR = 1.25
    POSITION_LOCK_MARGIN_RATIO = 0.55
    TOP_BAND_SAFE_MARGIN_RATIO = 0.85
    NAVIGATION_STARTUP_TIMEOUT = 30.0
    EXACT_ROUTE_LIMIT = 14
    TRANS_SKIP_THRESHOLD = 0.03
    TRANS_ACCEL_EFF = 0.021
    TRANS_CRUISE_DIST = 1.4
    TRANS_CRUISE_SPEED = 1.05
    ROT_SKIP_THRESHOLD = 0.02
    ROT_ACCEL_EFF = 0.18
    ROT_CRUISE_ANGLE = 0.9
    ROT_CRUISE_SPEED = 0.45
    ROUTE_SETTLE_TIME = 0.25
    ROUTE_ROLLOUT_CANDIDATES = 24
    ROUTE_ROLLOUT_DT = 0.045
    ROUTE_ROLLOUT_AVAIL_STRIDE = 2
    ROUTE_ROLLOUT_SWITCH_MARGIN = 0.10
    ROUTE_POLISH_PASSES = 2
    ROUTE_POLISH_TOP_K = 20
    ROUTE_SMOOTH_TURN_WEIGHT = 0.35
    ROUTE_INITIAL_POLISH_CANDIDATES = 8
    STABLE_LINEAR_SPEED = 0.068
    STABLE_ANGULAR_SPEED = 0.088
    STABLE_HOLD_TIME = 0.10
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

        self._mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self._mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self._checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        self._state_lock = threading.Lock()
        self._started = False
        self._action_active = False
        self._command_safe = True
        self._checkpoint_safe = True
        self._wrench_runtime = self.USE_WRENCH_CONTROL
        self._stop_requested = False
        self._mission_started_at = None
        self._goalpoint_id = None
        self._passing_goal = False
        self._refine_cancel = None
        self._active_refiner = None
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

    def _notify_mission_start(self):
        timeout = min(10.0, self._remaining_time() - self.FINISH_RESERVE)
        if timeout <= 0.0:
            return False
        rospy.wait_for_service('/event/mission_start', timeout=timeout)
        response = self._mission_start()
        rospy.loginfo('mission_start: success=%s message=%s', response.success, response.message)
        return response.success

    def _notify_mission_finished(self):
        timeout = min(5.0, self._remaining_time())
        if timeout <= 0.0:
            rospy.logerr('Mission deadline reached before finish notification')
            return False
        rospy.wait_for_service('/event/mission_finished', timeout=timeout)
        response = self._mission_finished()
        rospy.loginfo('mission_finished: success=%s message=%s', response.success, response.message)
        return response.success

    @staticmethod
    def _smoothstep(edge0, edge1, value):
        if edge1 <= edge0:
            return 1.0 if value >= edge1 else 0.0
        t = max(0.0, min(1.0, (value - edge0) / (edge1 - edge0)))
        return t * t * (3.0 - 2.0 * t)

    @staticmethod
    def _slew_limit_vec3(target, previous, max_delta):
        if max_delta <= 0.0:
            return list(target)
        delta = (target[0] - previous[0], target[1] - previous[1], target[2] - previous[2])
        norm = math.sqrt(delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2])
        if norm <= max_delta or norm <= 1e-12:
            return [target[0], target[1], target[2]]
        scale = max_delta / norm
        return [
            previous[0] + delta[0] * scale,
            previous[1] + delta[1] * scale,
            previous[2] + delta[2] * scale,
        ]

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
        # A missing target attitude means keep the default identity orientation.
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
        attitude_data = attitude
        centering_bands = self._parse_bands(attitude_data.get('centering_bands'), attitude=True)
        roll_bands = self._parse_bands(attitude_data.get('roll_bands'), attitude=True)

        return {
            'checkpoint_id': int(checkpoint_id),
            'position': position,
            'quaternion': quaternion,
            'marker_position': marker_position,
            'distance_bands': distance_bands or [(0.2, 3), (0.4, 2), (0.6, 1)],
            'centering_bands': centering_bands,
            'roll_bands': roll_bands,
        }

    def _get_checkpoint_targets(self, fast_start=False):
        timeout = min(10.0, self._remaining_time() - self.FINISH_RESERVE)
        if timeout <= 0.0:
            raise RuntimeError('mission deadline reached before checkpoint lookup')
        rospy.wait_for_service('/mission/get_checkpoints', timeout=timeout)
        response = self._checkpoints()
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
        route = (self._plan_initial_route(targets, goalpoint_id)
                 if fast_start else self._plan_short_route(targets, goalpoint_id))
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
            route = self._fixed_checkpoint_route(route, goalpoint_id)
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
        norm = math.sqrt(sum(value * value for value in quaternion))
        if norm <= 1e-9:
            return [0.0, 0.0, 0.0, 1.0]
        return [value / norm for value in quaternion]

    @staticmethod
    def _unit_vector(vector):
        norm = math.sqrt(sum(value * value for value in vector))
        if norm <= 1e-9:
            return [0.0, 0.0, 0.0]
        return [value / norm for value in vector]

    @staticmethod
    def _rotate_vector(vector, quaternion):
        x, y, z, w = quaternion
        vx, vy, vz = vector
        return [
            (w*w + x*x - y*y - z*z)*vx + 2.0*(x*y - w*z)*vy + 2.0*(x*z + w*y)*vz,
            2.0*(x*y + w*z)*vx + (w*w - x*x + y*y - z*z)*vy + 2.0*(y*z - w*x)*vz,
            2.0*(x*z - w*y)*vx + 2.0*(y*z + w*x)*vy + (w*w - x*x - y*y + z*z)*vz,
        ]

    @staticmethod
    def _vector_angle_deg(left, right):
        dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(left, right))))
        return math.degrees(math.acos(dot))

    @staticmethod
    def _quaternion_multiply(left, right):
        x1, y1, z1, w1 = left
        x2, y2, z2, w2 = right
        return [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ]

    @classmethod
    def _quaternion_from_vectors(cls, source, target):
        src = cls._unit_vector(source)
        dst = cls._unit_vector(target)
        dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(src, dst))))
        if dot > 0.999999:
            return [0.0, 0.0, 0.0, 1.0]
        if dot < -0.999999:
            ortho = [0.0, 1.0, 0.0] if abs(src[0]) > 0.9 else [1.0, 0.0, 0.0]
            axis = cls._unit_vector([
                src[1] * ortho[2] - src[2] * ortho[1],
                src[2] * ortho[0] - src[0] * ortho[2],
                src[0] * ortho[1] - src[1] * ortho[0],
            ])
            return [axis[0], axis[1], axis[2], 0.0]
        cross = [
            src[1] * dst[2] - src[2] * dst[1],
            src[2] * dst[0] - src[0] * dst[2],
            src[0] * dst[1] - src[1] * dst[0],
        ]
        return cls._normalize_quaternion([cross[0], cross[1], cross[2], 1.0 + dot])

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
        view_axis = cls._unit_vector([
            marker_position[axis] - position[axis] for axis in range(3)
        ])
        if sum(value * value for value in view_axis) < 1e-12:
            return ref_q
        ref_forward = cls._unit_vector(cls._rotate_vector([1.0, 0.0, 0.0], ref_q))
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
            q_roll = [
                view_axis[0] * sin_half,
                view_axis[1] * sin_half,
                view_axis[2] * sin_half,
                math.cos(half),
            ]
            aligned = cls._normalize_quaternion(cls._quaternion_multiply(q_roll, aligned))
        return aligned

    @staticmethod
    def _band_level(value, bands):
        for threshold, level in bands:
            if value <= threshold:
                return level
        return 0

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
            view_axis = self._unit_vector([
                checkpoint['marker_position'][axis] - position[axis] for axis in range(3)])
            camera_forward = self._unit_vector(self._rotate_vector([1.0, 0.0, 0.0], quaternion))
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
        return math.sqrt(sum(
            (left_position[axis] - right_position[axis]) ** 2 for axis in range(3)))

    @classmethod
    def _pose_leg_time(cls, left_position, left_orientation, right_position, right_orientation,
                       use_wrench=None):
        if use_wrench is None:
            use_wrench = cls.USE_WRENCH_CONTROL
        distance = cls._distance_between(left_position, right_position)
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
            return max(trans_time, rot_time) + cls.ROUTE_SETTLE_TIME
        if distance <= cls.TRANS_SKIP_THRESHOLD:
            trans_time = 0.0
        else:
            trans_time = 4.0 + distance * 13.0
        if angle <= cls.ROT_SKIP_THRESHOLD:
            rot_time = 0.0
        else:
            rot_time = 4.2 * angle
        return max(trans_time, rot_time) + 3.5

    @classmethod
    def _phys_leg_time(cls, left_position, left_orientation, right_position, right_orientation):
        """Anisotropic thrust and torque leg estimate for route candidate generation."""
        distance = cls._distance_between(left_position, right_position)
        dot_q = sum(left_orientation[i] * right_orientation[i] for i in range(4))
        angle = 2.0 * math.acos(min(1.0, abs(dot_q)))
        eff_dist = max(0.0, distance - 0.10)
        if eff_dist <= 0.02 or distance <= 1e-6:
            trans_time = 0.0
        else:
            q1_conj = (-left_orientation[0], -left_orientation[1],
                       -left_orientation[2], left_orientation[3])
            q2_conj = (-right_orientation[0], -right_orientation[1],
                       -right_orientation[2], right_orientation[3])
            dir_world = (
                (right_position[0] - left_position[0]) / distance,
                (right_position[1] - left_position[1]) / distance,
                (right_position[2] - left_position[2]) / distance,
            )
            dir_start = cls._rotate_vector(dir_world, q1_conj)
            dir_end = cls._rotate_vector(dir_world, q2_conj)
            f_start = cls._available_axis_force(dir_start, (0.0, 0.0, 0.0), 1.0)
            f_end = cls._available_axis_force(dir_end, (0.0, 0.0, 0.0), 1.0)
            f_brake = cls._available_axis_force(
                (-dir_end[0], -dir_end[1], -dir_end[2]), (0.0, 0.0, 0.0), 1.0)
            a_accel = (0.9313 * f_start + 0.0687 * f_end) * 1.44 / cls.BODY_MASS
            a_brake = f_brake * 0.97 / cls.BODY_MASS
            a_eff = (2.0 * a_accel * a_brake) / max(1e-5, a_accel + a_brake)
            v_max = 0.3345
            d_ramp = (v_max * v_max) / a_eff
            trans_time = (
                2.0 * math.sqrt(eff_dist / a_eff)
                if eff_dist <= d_ramp
                else 2.0 * math.sqrt(d_ramp / a_eff) + (eff_dist - d_ramp) / v_max
            )
        if angle <= cls.ROT_SKIP_THRESHOLD:
            rot_time = 0.0
        else:
            q_target = [-v for v in right_orientation] if dot_q < 0.0 else right_orientation
            qe = cls._quaternion_multiply(
                (-q_target[0], -q_target[1], -q_target[2], q_target[3]), left_orientation)
            if qe[3] < 0.0:
                qe = [-v for v in qe]
            sin_half = math.sqrt(qe[0] * qe[0] + qe[1] * qe[1] + qe[2] * qe[2])
            tau = (
                cls._max_axis_torque((-qe[0] / sin_half, -qe[1] / sin_half, -qe[2] / sin_half))
                if sin_half > 1e-7 else 0.0020
            )
            alpha = (tau / cls.BODY_INERTIA) * 1.4569
            w_max = 1.10
            ang_ramp = (w_max * w_max) / max(1e-5, alpha)
            rot_time = (
                2.0 * math.sqrt(angle / alpha)
                if angle <= ang_ramp
                else 2.0 * math.sqrt(ang_ramp / alpha) + (angle - ang_ramp) / w_max
            )
        return max(trans_time, rot_time) + 0.0875 * min(trans_time, rot_time) + 0.3312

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

    def _estimate_route_time(self, checkpoints, use_rollout=True):
        with self._state_lock:
            position = self._current_position
            orientation = self._current_orientation
        if position is None:
            return float('inf')
        orientation = orientation or [0.0, 0.0, 0.0, 1.0]
        if use_rollout and self._wrench_runtime and len(checkpoints) >= 5:
            oris = [self._checkpoint_route_orientation(cp) for cp in checkpoints]
            return self._fast_simulate_route(
                position, orientation, checkpoints, oris,
                sim_mode=self._sim_mode) * 1.06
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
        orientation = orientation or [0.0, 0.0, 0.0, 1.0]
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
                # Position is already safely inside the top band: hold position
                # and re-aim directly at the marker to fix centering/roll fast.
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

        # Avoid repeating a clearly bad approach. Retry only near the outer scoring
        # margins, where a small pose/aim adjustment can plausibly gain points.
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
        orientation = orientation or [0.0, 0.0, 0.0, 1.0]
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
            time.sleep(0.04)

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

    @classmethod
    def _solve_tsp_order(cls, count, start_costs, leg_costs, end_costs, fallback_dists=None):
        """Return visit order indices (0..count-1) via Held-Karp or greedy + 2-opt."""
        if count <= 0:
            return []
        if count <= cls.EXACT_ROUTE_LIMIT:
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
            last = min(range(count), key=lambda idx: costs[(full_mask, idx)] + end_costs[idx])
            order = []
            mask = full_mask
            while last is not None:
                order.append(last)
                previous = parents[(mask, last)]
                mask ^= 1 << last
                last = previous
            order.reverse()
            return order

        pool = list(range(count))
        order = []
        last = None
        while pool:
            if last is None:
                nxt = min(pool, key=lambda idx: (start_costs[idx], idx))
            else:
                nxt = min(
                    pool,
                    key=lambda idx: (
                        leg_costs[last][idx],
                        fallback_dists[last][idx] if fallback_dists is not None else 0.0,
                        idx,
                    ),
                )
            order.append(nxt)
            pool.remove(nxt)
            last = nxt

        def order_cost(seq):
            total = start_costs[seq[0]] + end_costs[seq[-1]]
            for k in range(len(seq) - 1):
                total += leg_costs[seq[k]][seq[k + 1]]
            return total

        best_cost = order_cost(order)
        improved = True
        while improved and len(order) > 2:
            improved = False
            for i in range(len(order) - 1):
                for j in range(i + 1, len(order)):
                    cand = order[:i] + list(reversed(order[i:j + 1])) + order[j + 1:]
                    cand_cost = order_cost(cand)
                    if cand_cost + 1e-6 < best_cost:
                        order = cand
                        best_cost = cand_cost
                        improved = True
        return order

    @staticmethod
    def _svd_3x3_sym_jacobi(mat):
        """Exact 3x3 symmetric eigendecomposition (V^T A V = diag) via cyclic Jacobi."""
        a = [[float(mat[r][c]) for c in range(3)] for r in range(3)]
        v = [[1.0 if r == c else 0.0 for c in range(3)] for r in range(3)]
        for _ in range(32):
            p, q, mx = 0, 1, abs(a[0][1])
            for r, c in ((0, 2), (1, 2)):
                val = abs(a[r][c])
                if val > mx:
                    p, q, mx = r, c, val
            if mx < 1e-12:
                break
            diff = a[q][q] - a[p][p]
            if abs(diff) < 1e-15:
                t = 1.0
            else:
                tau = diff / (2.0 * a[p][q])
                t = (1.0 / (abs(tau) + math.sqrt(1.0 + tau * tau))) * (1.0 if tau >= 0.0 else -1.0)
            c = 1.0 / math.sqrt(1.0 + t * t)
            s = t * c
            tau_r = s / (1.0 + c)
            apq = a[p][q]
            a[p][q] = a[q][p] = 0.0
            a[p][p] -= t * apq
            a[q][q] += t * apq
            for r in range(3):
                if r != p and r != q:
                    arp, arq = a[r][p], a[r][q]
                    nrp = arp - s * (arq + tau_r * arp)
                    nrq = arq + s * (arp - tau_r * arq)
                    a[r][p] = a[p][r] = nrp
                    a[r][q] = a[q][r] = nrq
            for r in range(3):
                vrp, vrq = v[r][p], v[r][q]
                v[r][p] = vrp - s * (vrq + tau_r * vrp)
                v[r][q] = vrq + s * (vrp - tau_r * vrq)
        idx = sorted(range(3), key=lambda k: -a[k][k])
        sig = [math.sqrt(max(0.0, a[k][k])) for k in idx]
        axes = [[v[r][k] for r in range(3)] for k in idx]
        return sig, axes

    @classmethod
    def _compute_route_svd_basis(cls, start_pos, pts, goal_pos):
        """Right singular vectors V=[v1,v2,v3] and singular values of checkpoint cloud."""
        n = len(pts)
        if n <= 0:
            return [0.0, 0.0, 0.0], ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])
        mean_p = [sum(p[k] for p in pts) / n for k in range(3)]
        cov = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
        for p in pts:
            d = [p[k] - mean_p[k] for k in range(3)]
            for r in range(3):
                for c in range(3):
                    cov[r][c] += d[r] * d[c]
        sig, axes = cls._svd_3x3_sym_jacobi(cov)
        v1, v2 = axes[0], axes[1]
        ref = ([goal_pos[k] - start_pos[k] for k in range(3)]
               if goal_pos is not None else [mean_p[k] - start_pos[k] for k in range(3)])
        dot_ref1 = ref[0] * v1[0] + ref[1] * v1[1] + ref[2] * v1[2]
        if dot_ref1 < -1e-12:
            v1 = [-x for x in v1]
        elif abs(dot_ref1) <= 1e-12:
            dom1 = max(range(3), key=lambda k: abs(v1[k]))
            if v1[dom1] < 0.0:
                v1 = [-x for x in v1]
        dom2 = max(range(3), key=lambda k: abs(v2[k]))
        if v2[dom2] < 0.0:
            v2 = [-x for x in v2]
        v3 = [
            v1[1] * v2[2] - v1[2] * v2[1],
            v1[2] * v2[0] - v1[0] * v2[2],
            v1[0] * v2[1] - v1[1] * v2[0],
        ]
        return sig, (v1, v2, v3)

    @classmethod
    def _compute_phys_leg_tables(cls, start_pos, start_ori, rem_pos, rem_ori, goal_pos, goal_ori):
        """Precompute physical leg-time tables used by route seeding and Or-opt/2-opt scoring."""
        count = len(rem_pos)
        p_start = [cls._phys_leg_time(start_pos, start_ori, rem_pos[i], rem_ori[i])
                   for i in range(count)]
        p_leg = [
            [cls._phys_leg_time(rem_pos[i], rem_ori[i], rem_pos[j], rem_ori[j]) if i != j else 0.0
             for j in range(count)]
            for i in range(count)
        ]
        p_end = [
            cls._phys_leg_time(rem_pos[i], rem_ori[i], goal_pos, goal_ori)
            if goal_pos is not None else 0.0
            for i in range(count)
        ]
        return p_start, p_leg, p_end

    @staticmethod
    def _route_heuristic_score(seq, start_pos, rem_pos, goal_pos, phys_tables):
        """Score a candidate sequence by physical leg sum plus sharp-corner momentum penalty."""
        p_start, p_leg, p_end = phys_tables
        tot = p_start[seq[0]] + p_end[seq[-1]]
        for k in range(len(seq) - 1):
            tot += p_leg[seq[k]][seq[k + 1]]
        pts = [start_pos] + [rem_pos[k] for k in seq]
        if goal_pos is not None:
            pts.append(goal_pos)
        for k in range(1, len(pts) - 1):
            dx1 = pts[k][0] - pts[k - 1][0]
            dy1 = pts[k][1] - pts[k - 1][1]
            dz1 = pts[k][2] - pts[k - 1][2]
            d1 = math.sqrt(dx1 * dx1 + dy1 * dy1 + dz1 * dz1)
            dx2 = pts[k + 1][0] - pts[k][0]
            dy2 = pts[k + 1][1] - pts[k][1]
            dz2 = pts[k + 1][2] - pts[k][2]
            d2 = math.sqrt(dx2 * dx2 + dy2 * dy2 + dz2 * dz2)
            if d1 > 0.05 and d2 > 0.05:
                cos_t = max(-1.0, min(1.0, (dx1 * dx2 + dy1 * dy2 + dz1 * dz2) / (d1 * d2)))
                weight = min(1.0, d1 / 0.45) * min(1.0, d2 / 0.45)
                tot += 1.8 * weight * max(0.0, 0.5 - 0.5 * cos_t)
        return tot

    @staticmethod
    def _classify_route_mode(sig, count):
        """Classify checkpoint layout as 1D 'linear' corridor vs scattered 2D/3D 'svd'."""
        if count <= 2:
            return 'linear'
        r_perp = math.sqrt((sig[1] * sig[1] + sig[2] * sig[2]) / max(1, count))
        ratio_12 = sig[0] / max(1e-6, sig[1])
        return 'linear' if (r_perp <= 0.30 or ratio_12 >= 6.5) else 'svd'

    @classmethod
    def _generate_route_candidates(cls, start_pos, start_ori, remaining, rem_oris,
                                   goal, goal_ori, base_order, max_cands,
                                   phys_tables=None, svd_data=None, route_mode=None):
        """Build candidate orderings using 1D linear axis seeds or 3D SVD seeds."""
        count = len(remaining)
        rem_pos = [item['position'] for item in remaining]
        goal_pos = goal['position'] if goal is not None else None

        if svd_data is None:
            svd_data = cls._compute_route_svd_basis(start_pos, rem_pos, goal_pos)
        sig, (v1, v2, v3) = svd_data
        if route_mode is None:
            route_mode = cls._classify_route_mode(sig, count)
        z_pts = []
        for p in rem_pos:
            d = [p[k] - start_pos[k] for k in range(3)]
            z_pts.append((
                d[0] * v1[0] + d[1] * v1[1] + d[2] * v1[2],
                d[0] * v2[0] + d[1] * v2[1] + d[2] * v2[2],
                d[0] * v3[0] + d[1] * v3[1] + d[2] * v3[2],
            ))
        z_goal = None
        if goal_pos is not None:
            dg = [goal_pos[k] - start_pos[k] for k in range(3)]
            z_goal = (
                dg[0] * v1[0] + dg[1] * v1[1] + dg[2] * v1[2],
                dg[0] * v2[0] + dg[1] * v2[1] + dg[2] * v2[2],
                dg[0] * v3[0] + dg[1] * v3[1] + dg[2] * v3[2],
            )

        def build_order(cost_fn):
            sc = [cost_fn(start_pos, start_ori, rp, ro) for rp, ro in zip(rem_pos, rem_oris)]
            lc = [
                [cost_fn(rem_pos[i], rem_oris[i], rem_pos[j], rem_oris[j]) if i != j else 0.0
                 for j in range(count)]
                for i in range(count)
            ]
            ec = [
                cost_fn(rem_pos[i], rem_oris[i], goal_pos, goal_ori) if goal_pos is not None else 0.0
                for i in range(count)
            ]
            return cls._solve_tsp_order(count, sc, lc, ec)

        if phys_tables is None:
            phys_tables = cls._compute_phys_leg_tables(
                start_pos, start_ori, rem_pos, rem_oris, goal_pos, goal_ori)
        p_start, p_leg, p_end = phys_tables
        order_phys = cls._solve_tsp_order(count, p_start, p_leg, p_end)
        order_dist = build_order(lambda p1, q1, p2, q2: cls._distance_between(p1, p2))
        order_iso = build_order(lambda p1, q1, p2, q2: (
            cls._distance_between(p1, p2) / 0.38 +
            0.55 * math.sqrt(max(0.0, 2.0 * math.acos(min(1.0, abs(
                q1[0] * q2[0] + q1[1] * q2[1] + q1[2] * q2[2] + q1[3] * q2[3])))))
        ))

        rev_base = list(reversed(base_order))
        rev_phys = list(reversed(order_phys))
        if route_mode == 'linear':
            order_lin_fwd = sorted(range(count), key=lambda i: (z_pts[i][0], i))
            order_lin_rev = list(reversed(order_lin_fwd))
            raw_seeds = (base_order, rev_base, order_phys, rev_phys,
                         order_lin_fwd, order_lin_rev, order_dist, order_iso)
            expand_bases = (base_order, rev_base, order_phys, order_lin_fwd)
        else:
            ratio_12 = min(6.0, sig[0] / max(0.25, sig[1]))
            lat_scale = 0.25 * min(2.0, max(0.5, ratio_12 / 3.0))
            svd_sc = [
                p_start[i] + lat_scale * math.sqrt(z_pts[i][1] ** 2 + z_pts[i][2] ** 2)
                for i in range(count)
            ]
            svd_lc = [[0.0] * count for _ in range(count)]
            for i in range(count):
                for j in range(count):
                    if i != j:
                        dlat = math.sqrt((z_pts[j][1] - z_pts[i][1]) ** 2 + (z_pts[j][2] - z_pts[i][2]) ** 2)
                        svd_lc[i][j] = p_leg[i][j] + lat_scale * dlat
            svd_ec = [
                p_end[i] + (
                    lat_scale * math.sqrt((z_goal[1] - z_pts[i][1]) ** 2 + (z_goal[2] - z_pts[i][2]) ** 2)
                    if z_goal is not None else 0.0
                )
                for i in range(count)
            ]
            order_svd_dp = cls._solve_tsp_order(count, svd_sc, svd_lc, svd_ec)

            pool_svd = list(range(count))
            order_svd_fwd = []
            p_cur = start_pos
            z_cur = (0.0, 0.0, 0.0)
            while pool_svd:
                best_i = pool_svd[0]
                best_c = float('inf')
                for i in pool_svd:
                    d = cls._distance_between(p_cur, rem_pos[i])
                    dz1 = z_pts[i][0] - z_cur[0]
                    dlat = math.sqrt((z_pts[i][1] - z_cur[1]) ** 2 + (z_pts[i][2] - z_cur[2]) ** 2)
                    c = d + (1.6 * (-dz1) if dz1 < -0.20 else 0.0) + 0.35 * dlat
                    if c < best_c:
                        best_c = c
                        best_i = i
                order_svd_fwd.append(best_i)
                p_cur = rem_pos[best_i]
                z_cur = z_pts[best_i]
                pool_svd.remove(best_i)

            order_svd_strict = sorted(
                range(count),
                key=lambda i: (math.floor(z_pts[i][0] * 10.0 + 0.5),
                               z_pts[i][1] ** 2 + z_pts[i][2] ** 2, i),
            )
            raw_seeds = (base_order, rev_base, order_phys, rev_phys, order_dist, order_iso,
                         order_svd_dp, order_svd_fwd, order_svd_strict)
            expand_bases = (base_order, rev_base, order_phys, order_svd_dp, order_svd_fwd)

        seeds = []
        seen = set()
        for cand in raw_seeds:
            tc = tuple(cand)
            if tc not in seen:
                seen.add(tc)
                seeds.append(cand)

        neighbors = []
        for seed in expand_bases:
            m = len(seed)
            for i in range(m - 1):
                for j in range(i + 1, m):
                    cand = seed[:i] + list(reversed(seed[i:j + 1])) + seed[j + 1:]
                    tc = tuple(cand)
                    if tc not in seen:
                        seen.add(tc)
                        neighbors.append((cls._route_heuristic_score(
                            cand, start_pos, rem_pos, goal_pos, phys_tables), cand))
            for i in range(m):
                item = seed[i]
                stripped = seed[:i] + seed[i + 1:]
                for j in range(m):
                    if j == i:
                        continue
                    cand = stripped[:j] + [item] + stripped[j:]
                    tc = tuple(cand)
                    if tc not in seen:
                        seen.add(tc)
                        neighbors.append((cls._route_heuristic_score(
                            cand, start_pos, rem_pos, goal_pos, phys_tables), cand))

        neighbors.sort(key=lambda pair: (pair[0], pair[1]))
        for _, cand in neighbors[:max(0, max_cands - len(seeds))]:
            seeds.append(cand)
        return seeds[:max_cands]

    @classmethod
    def _fast_simulate_route(cls, start_pos, start_ori, route_items, route_oris,
                             sim_mode='regular', cutoff=float('inf')):
        """Fast 6-DOF closed-loop controller rollout capturing carryover & fan coupling."""
        step_dt = cls.ROUTE_ROLLOUT_DT
        avail_stride = cls.ROUTE_ROLLOUT_AVAIL_STRIDE
        pos0, pos1, pos2 = float(start_pos[0]), float(start_pos[1]), float(start_pos[2])
        v0 = v1 = v2 = 0.0
        q0, q1, q2, q3 = float(start_ori[0]), float(start_ori[1]), float(start_ori[2]), float(start_ori[3])
        qn = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
        if qn > 1e-12:
            q0, q1, q2, q3 = q0 / qn, q1 / qn, q2 / qn, q3 / qn
        else:
            q0, q1, q2, q3 = 0.0, 0.0, 0.0, 1.0
        o0 = o1 = o2 = 0.0

        delay_n = max(1, int(round(0.10 / step_dt)))
        ring = [(pos0, pos1, pos2, q0, q1, q2, q3, v0, v1, v2, o0, o1, o2)] * delay_n
        ring_i = 0

        mass = cls.BODY_MASS
        inv_m = 1.0 / mass
        inertia = cls.BODY_INERTIA
        inv_i = 1.0 / inertia
        f_limit = cls.WRENCH_FAN_TOTAL_LIMIT
        a_act = 1.0 - 0.5 ** (step_dt / 0.01)
        cfb0 = cfb1 = cfb2 = 0.0
        ctb0 = ctb1 = ctb2 = 0.0

        k_dt = step_dt / cls.WRENCH_CONTROL_DT
        ve_a = 1.0 - (1.0 - cls.WRENCH_VEL_EMA_ALPHA) ** k_dt
        ve_keep = 1.0 - ve_a
        av_up_a = 1.0 - (1.0 - cls.WRENCH_AVAIL_UP_ALPHA) ** k_dt
        av_up_keep = 1.0 - av_up_a
        ie_decay = 0.85 ** k_dt

        wf0 = cls.FAN_WP[4][0]
        wf1 = cls.FAN_WP[1][1]
        wf2 = cls.FAN_WP[2][2]
        wt0 = cls.FAN_WP[1][3]
        wt1 = cls.FAN_WP[2][4]
        wt2 = cls.FAN_WP[0][5]
        v_max = cls.LINEAR_MAX_SPEED
        v_near_max = cls.WRENCH_LINEAR_NEAR_MAX_SPEED
        kv_lin = cls.LINEAR_VELOCITY_GAIN
        ka_acc = cls.LINEAR_ACCEL_GAIN
        ka_brk = cls.LINEAR_BRAKE_ACCEL_GAIN
        ka_far_add = cls.WRENCH_FAR_ACCEL_GAIN_BOOST
        far_d_near = cls.WRENCH_FAR_BOOST_NEAR_DIST
        far_d_far = cls.WRENCH_FAR_BOOST_FAR_DIST
        far_brk_add = cls.WRENCH_FAR_BRAKE_SAFETY_BOOST
        far_del_rel = cls.WRENCH_FAR_DELAY_RELAX
        far_lpf_add = cls.WRENCH_FAR_LPF_BOOST
        far_slew_add = cls.WRENCH_FAR_SLEW_BOOST
        ki_hov = cls.WRENCH_HOVER_KI
        mx_i = cls.WRENCH_HOVER_INT_LIMIT / max(1e-6, ki_hov)
        ang_wmax = cls.ANGULAR_MAX_SPEED
        ang_kg = cls.ANGULAR_RATE_GAIN
        ts_k = cls.ANGULAR_TORQUE_GAIN * inertia
        nav_comp = cls.WRENCH_NAV_DELAY_COMP
        smooth = cls._smoothstep

        def fan_f(f0, f1, f2):
            fl0 = fl1 = fl2 = fl3 = fl4 = fl5 = fl6 = fl7 = 0.0
            if f0 > 0.0:
                v = wf0 * f0; fl4 += v; fl5 += v; fl6 += v; fl7 += v
            elif f0 < 0.0:
                v = -wf0 * f0; fl0 += v; fl1 += v; fl2 += v; fl3 += v
            if f1 > 0.0:
                v = wf1 * f1; fl1 += v; fl2 += v; fl6 += v; fl7 += v
            elif f1 < 0.0:
                v = -wf1 * f1; fl0 += v; fl3 += v; fl4 += v; fl5 += v
            if f2 > 0.0:
                v = wf2 * f2; fl2 += v; fl3 += v; fl4 += v; fl7 += v
            elif f2 < 0.0:
                v = -wf2 * f2; fl0 += v; fl1 += v; fl5 += v; fl6 += v
            return fl0, fl1, fl2, fl3, fl4, fl5, fl6, fl7

        def fan_t(t0, t1, t2):
            fl0 = fl1 = fl2 = fl3 = fl4 = fl5 = fl6 = fl7 = 0.0
            if t0 > 0.0:
                v = wt0 * t0; fl1 += v; fl3 += v; fl4 += v; fl6 += v
            elif t0 < 0.0:
                v = -wt0 * t0; fl0 += v; fl2 += v; fl5 += v; fl7 += v
            if t1 > 0.0:
                v = wt1 * t1; fl2 += v; fl3 += v; fl5 += v; fl6 += v
            elif t1 < 0.0:
                v = -wt1 * t1; fl0 += v; fl1 += v; fl4 += v; fl7 += v
            if t2 > 0.0:
                v = wt2 * t2; fl0 += v; fl3 += v; fl6 += v; fl7 += v
            elif t2 < 0.0:
                v = -wt2 * t2; fl1 += v; fl2 += v; fl4 += v; fl5 += v
            return fl0, fl1, fl2, fl3, fl4, fl5, fl6, fl7

        def bisect_span(a0, a1, a2, a3, a4, a5, a6, a7,
                        c0, c1, c2, c3, c4, c5, c6, c7, ra, rc, upper):
            # Seminorm R(m*a + c) satisfies |R(m*a + c) - m*R(a)| <= R(c), tightening the bracket.
            lo = (f_limit - rc) / ra
            if lo < 0.0:
                lo = 0.0
            elif lo > upper:
                lo = upper
            hi = (f_limit + rc) / ra
            if hi > upper:
                hi = upper
            for _ in range(6):
                m = 0.5 * (lo + hi)
                x0 = a0 * m + c0; x1 = a1 * m + c1; x2 = a2 * m + c2; x3 = a3 * m + c3
                x4 = a4 * m + c4; x5 = a5 * m + c5; x6 = a6 * m + c6; x7 = a7 * m + c7
                if (max(x0, x1, x2, x3, x4, x5, x6, x7) - min(x0, x1, x2, x3, x4, x5, x6, x7)) <= f_limit:
                    lo = m
                else:
                    hi = m
            return lo

        def avail_fast(d0, d1, d2, b0, b1, b2, b3, b4, b5, b6, b7, hs):
            a0, a1, a2, a3, a4, a5, a6, a7 = fan_f(d0, d1, d2)
            ra = max(a0, a1, a2, a3, a4, a5, a6, a7) - min(a0, a1, a2, a3, a4, a5, a6, a7)
            if ra < 1e-12:
                return 0.19
            c0, c1, c2, c3 = b0 * hs, b1 * hs, b2 * hs, b3 * hs
            c4, c5, c6, c7 = b4 * hs, b5 * hs, b6 * hs, b7 * hs
            rc = max(c0, c1, c2, c3, c4, c5, c6, c7) - min(c0, c1, c2, c3, c4, c5, c6, c7)
            lo = bisect_span(a0, a1, a2, a3, a4, a5, a6, a7, c0, c1, c2, c3, c4, c5, c6, c7, ra, rc, 0.19)
            return lo if lo > 0.01 else 0.01

        def scale_force_fast(f0, f1, f2, b0, b1, b2, b3, b4, b5, b6, b7, rb):
            a0, a1, a2, a3, a4, a5, a6, a7 = fan_f(f0, f1, f2)
            x0 = a0 + b0; x1 = a1 + b1; x2 = a2 + b2; x3 = a3 + b3
            x4 = a4 + b4; x5 = a5 + b5; x6 = a6 + b6; x7 = a7 + b7
            if (max(x0, x1, x2, x3, x4, x5, x6, x7) - min(x0, x1, x2, x3, x4, x5, x6, x7)) <= f_limit:
                return f0, f1, f2
            if rb >= f_limit:
                return 0.0, 0.0, 0.0
            ra = max(a0, a1, a2, a3, a4, a5, a6, a7) - min(a0, a1, a2, a3, a4, a5, a6, a7)
            if ra < 1e-12:
                return f0, f1, f2
            lo = bisect_span(a0, a1, a2, a3, a4, a5, a6, a7, b0, b1, b2, b3, b4, b5, b6, b7, ra, rb, 1.0)
            return f0 * lo, f1 * lo, f2 * lo

        total_t = 0.0
        for cp, qg in zip(route_items, route_oris):
            tp = cp['position']
            tx, ty, tz = tp[0], tp[1], tp[2]
            qg0, qg1, qg2, qg3 = qg[0], qg[1], qg[2], qg[3]
            dbands = cp['distance_bands']
            db0 = dbands[0][0] if dbands else 0.10
            pos_tol = min(cls.WRENCH_POS_TOL, db0 * 0.68)
            proj_lim = min(max(cls.WRENCH_POS_TOL * 1.16, 0.076), db0 * 0.76)
            att_tol = cls.WRENCH_ATT_TOL_DEG
            if sim_mode != 'beginners':
                if cp['centering_bands']:
                    att_tol = min(att_tol, cp['centering_bands'][0][0] * 0.68)
                if cp['roll_bands']:
                    att_tol = min(att_tol, cp['roll_bands'][0][0] * 0.68)
            mk = cp.get('marker_position') if sim_mode != 'beginners' else None
            ref_q = cp.get('quaternion')
            cent_lim = cp['centering_bands'][0][0] * 0.66 if (mk is not None and cp['centering_bands']) else 1e9
            roll_lim = cp['roll_bands'][0][0] * 0.66 if (mk is not None and cp['roll_bands']) else 1e9
            db_band = db0 * cls.WRENCH_BAND_POS_FACTOR
            cent_band = (cp['centering_bands'][0][0] * cls.WRENCH_BAND_ATT_FACTOR
                         if (mk is not None and cp['centering_bands']) else 1e9)
            roll_band = (cp['roll_bands'][0][0] * cls.WRENCH_BAND_ATT_FACTOR
                         if (mk is not None and cp['roll_bands']) else 1e9)
            att_band = max(att_tol, cls.WRENCH_BAND_ATT_DEG_CAP)
            if ref_q is not None:
                rnq = math.sqrt(sum(v * v for v in ref_q))
                if rnq > 1e-12:
                    rq0, rq1, rq2, rq3 = ref_q[0] / rnq, ref_q[1] / rnq, ref_q[2] / rnq, ref_q[3] / rnq
                else:
                    rq0, rq1, rq2, rq3 = qg0, qg1, qg2, qg3
                if rq3 < 0.0:
                    rq0, rq1, rq2, rq3 = -rq0, -rq1, -rq2, -rq3
            else:
                rq0, rq1, rq2, rq3 = qg0, qg1, qg2, qg3

            ve0 = ve1 = ve2 = 0.0
            have_ve = False
            filt_avail = None
            last_ra = 0.09
            pfb0 = pfb1 = pfb2 = 0.0
            ptb0 = ptb1 = ptb2 = 0.0
            ie0 = ie1 = ie2 = 0.0
            stable_t = -1.0
            band_t = -1.0
            el = 0.0
            tick = 0
            while el < 65.0:
                if total_t + el >= cutoff + 0.05:
                    return cutoff + 1.0
                mp0, mp1, mp2, mq0, mq1, mq2, mq3, mv0, mv1, mv2, mo0, mo1, mo2 = ring[ring_i]
                dx = tx - mp0; dy = ty - mp1; dz = tz - mp2
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)
                if not have_ve:
                    ve0, ve1, ve2 = mv0, mv1, mv2
                    have_ve = True
                else:
                    ve0 = ve_keep * ve0 + ve_a * mv0
                    ve1 = ve_keep * ve1 + ve_a * mv1
                    ve2 = ve_keep * ve2 + ve_a * mv2
                sp_ema = math.sqrt(ve0 * ve0 + ve1 * ve1 + ve2 * ve2)
                dot_q = qg0 * mq0 + qg1 * mq1 + qg2 * mq2 + qg3 * mq3
                if dot_q < 0.0:
                    qt0, qt1, qt2, qt3 = -qg0, -qg1, -qg2, -qg3
                else:
                    qt0, qt1, qt2, qt3 = qg0, qg1, qg2, qg3
                qc0, qc1, qc2, qc3 = -qt0, -qt1, -qt2, qt3
                qe0 = qc3 * mq0 + qc0 * mq3 + qc1 * mq2 - qc2 * mq1
                qe1 = qc3 * mq1 - qc0 * mq2 + qc1 * mq3 + qc2 * mq0
                qe2 = qc3 * mq2 + qc0 * mq1 - qc1 * mq0 + qc2 * mq3
                qe3 = qc3 * mq3 - qc0 * mq0 - qc1 * mq1 - qc2 * mq2
                if qe3 < 0.0:
                    qe0, qe1, qe2, qe3 = -qe0, -qe1, -qe2, -qe3
                sh = math.sqrt(qe0 * qe0 + qe1 * qe1 + qe2 * qe2)
                theta = 2.0 * math.atan2(sh, qe3)
                ang_deg = theta * 57.29577951308232
                sp_ang = math.sqrt(mo0 * mo0 + mo1 * mo1 + mo2 * mo2)
                if dist > 1e-6:
                    dw0, dw1, dw2 = dx / dist, dy / dist, dz / dist
                    va = ve0 * dw0 + ve1 * dw1 + ve2 * dw2
                else:
                    dw0 = dw1 = dw2 = 0.0
                    va = 0.0

                pdx = (mp0 + ve0 * nav_comp) - tx
                pdy = (mp1 + ve1 * nav_comp) - ty
                pdz = (mp2 + ve2 * nav_comp) - tz
                d_proj = math.sqrt(pdx * pdx + pdy * pdy + pdz * pdz)
                in_sc = (dist <= pos_tol and d_proj <= proj_lim and ang_deg <= att_tol and
                         sp_ema <= cls.WRENCH_VEL_TOL and sp_ang <= cls.WRENCH_OMEGA_TOL)
                if in_sc and mk is not None and (cent_lim < 1e8 or roll_lim < 1e8):
                    vx = mk[0] - mp0; vy = mk[1] - mp1; vz = mk[2] - mp2
                    vn = math.sqrt(vx * vx + vy * vy + vz * vz)
                    if vn > 1e-12:
                        vx /= vn; vy /= vn; vz /= vn
                        if cent_lim < 1e8:
                            cfx = 1.0 - 2.0 * (mq1 * mq1 + mq2 * mq2)
                            cfy = 2.0 * (mq0 * mq1 + mq3 * mq2)
                            cfz = 2.0 * (mq0 * mq2 - mq3 * mq1)
                            cd = max(-1.0, min(1.0, cfx * vx + cfy * vy + cfz * vz))
                            if math.degrees(math.acos(cd)) > cent_lim:
                                in_sc = False
                        if in_sc and roll_lim < 1e8:
                            tx_, ty_, tz_, tw_ = (mq0, mq1, mq2, mq3) if mq3 >= 0.0 else (-mq0, -mq1, -mq2, -mq3)
                            t_act = math.degrees(2.0 * math.atan2(tx_ * vx + ty_ * vy + tz_ * vz, tw_))
                            t_ref = math.degrees(2.0 * math.atan2(rq0 * vx + rq1 * vy + rq2 * vz, rq3))
                            if abs((t_act - t_ref + 180.0) % 360.0 - 180.0) > roll_lim:
                                in_sc = False
                in_band = (dist <= db_band and ang_deg <= att_band and
                           sp_ema <= cls.WRENCH_BAND_VEL_TOL and
                           sp_ang <= cls.WRENCH_BAND_OMEGA_TOL)
                if in_band and mk is not None and (cent_band < 1e8 or roll_band < 1e8):
                    vx = mk[0] - mp0; vy = mk[1] - mp1; vz = mk[2] - mp2
                    vn = math.sqrt(vx * vx + vy * vy + vz * vz)
                    if vn > 1e-12:
                        vx /= vn; vy /= vn; vz /= vn
                        if cent_band < 1e8:
                            cfx = 1.0 - 2.0 * (mq1 * mq1 + mq2 * mq2)
                            cfy = 2.0 * (mq0 * mq1 + mq3 * mq2)
                            cfz = 2.0 * (mq0 * mq2 - mq3 * mq1)
                            cd = max(-1.0, min(1.0, cfx * vx + cfy * vy + cfz * vz))
                            if math.degrees(math.acos(cd)) > cent_band:
                                in_band = False
                        if in_band and roll_band < 1e8:
                            tx_, ty_, tz_, tw_ = ((mq0, mq1, mq2, mq3) if mq3 >= 0.0
                                                  else (-mq0, -mq1, -mq2, -mq3))
                            t_act = math.degrees(2.0 * math.atan2(tx_ * vx + ty_ * vy + tz_ * vz, tw_))
                            t_ref = math.degrees(2.0 * math.atan2(rq0 * vx + rq1 * vy + rq2 * vz, rq3))
                            if abs((t_act - t_ref + 180.0) % 360.0 - 180.0) > roll_band:
                                in_band = False
                if in_band:
                    if band_t < 0.0:
                        band_t = el
                else:
                    band_t = -1.0
                if in_sc:
                    if stable_t < 0.0:
                        stable_t = el
                    if band_t >= 0.0 and el - band_t >= cls.WRENCH_HOLD_TIME and el - stable_t >= cls.WRENCH_BAND_STRICT_MIN_HOLD:
                        total_t += el
                        break
                    fast_c = (dist <= pos_tol * 0.72 and d_proj <= proj_lim * 0.72 and
                              ang_deg <= att_tol * 0.75 and sp_ema <= cls.WRENCH_FAST_VEL_TOL)
                    need_h = cls.WRENCH_FAST_HOLD_TIME if fast_c else cls.WRENCH_HOLD_TIME
                    if el - stable_t >= need_h:
                        total_t += el
                        break
                    hold_u = min(1.0, (el - stable_t + step_dt) / need_h)
                else:
                    stable_t = -1.0
                    hold_u = 0.0

                s_far = smooth(0.40, 0.70, dist) * (1.0 - smooth(120.0, 150.0, ang_deg))
                stb = (1.0 - smooth(0.016, 0.036, sp_ema)) * (1.0 - smooth(0.014, 0.032, va if va > 0.0 else 0.0))
                s_close = (1.0 - smooth(0.08, 0.22, dist)) * stb
                base_tl = cls.WRENCH_FAN_TORQUE_LIMIT + (
                    cls.WRENCH_FAN_CLOSE_TORQUE_LIMIT - cls.WRENCH_FAN_TORQUE_LIMIT) * s_close
                base_tl += (cls.WRENCH_FAN_FAR_TORQUE_LIMIT - base_tl) * s_far
                t_tr_e = 2.0 * math.sqrt((dist if dist > 0.02 else 0.02) / 0.036)
                t_rot_e = theta / 0.38 + 0.6
                urg = (
                    smooth(0.75, 1.25, t_rot_e / (t_tr_e if t_tr_e > 0.4 else 0.4)) *
                    max(smooth(15.0, 50.0, ang_deg), smooth(0.14, 0.28, sp_ang))
                )
                nbr = smooth(0.45, 0.75, dist) * (1.0 - smooth(0.12, 0.20, va if va > 0.0 else 0.0))
                boost_e = urg * (stb if stb > nbr else nbr)
                if cls.WRENCH_FAN_ROT_BOOST_TORQUE_LIMIT > base_tl:
                    base_tl += (cls.WRENCH_FAN_ROT_BOOST_TORQUE_LIMIT - base_tl) * boost_e
                s_brk = (
                    (1.0 - smooth(0.24, 0.42, dist)) * smooth(0.08, 0.15, dist) *
                    smooth(0.03, 0.075, va) *
                    (1.0 - max(smooth(6.0, 18.0, ang_deg), smooth(0.12, 0.24, sp_ang)))
                )
                tl = base_tl + (cls.WRENCH_FAN_BRAKE_TORQUE_LIMIT - base_tl) * s_brk
                t_slew = cls.WRENCH_TORQUE_SLEW + (cls.WRENCH_CLOSE_TORQUE_SLEW - cls.WRENCH_TORQUE_SLEW) * s_close

                if sh > 1e-7:
                    ea0, ea1, ea2 = -qe0 / sh, -qe1 / sh, -qe2 / sh
                    ow = -(mo0 * ea0 + mo1 * ea1 + mo2 * ea2)
                    te = theta - cls.WRENCH_ROT_LAG_COMP * (ow if ow > 0.0 else 0.0)
                    if te < 0.0:
                        te = 0.0
                    e0, e1, e2, e3, e4, e5, e6, e7 = fan_t(ea0, ea1, ea2)
                    mt = max(e0, e1, e2, e3, e4, e5, e6, e7) - min(e0, e1, e2, e3, e4, e5, e6, e7)
                    max_tau = (0.026 / mt) if mt > 1e-9 else 0.005
                    aa = (max_tau * (tl / 0.026) * cls.WRENCH_ROT_ALPHA_FACTOR) * inv_i
                    ws = min(ang_wmax, math.sqrt(2.0 * aa * te), ang_kg * te)
                    wc0, wc1, wc2 = ws * ea0, ws * ea1, ws * ea2
                else:
                    wc0 = wc1 = wc2 = 0.0
                tb0, tb1, tb2 = ts_k * (wc0 - mo0), ts_k * (wc1 - mo1), ts_k * (wc2 - mo2)
                t0f, t1f, t2f, t3f, t4f, t5f, t6f, t7f = fan_t(tb0, tb1, tb2)
                mft = max(t0f, t1f, t2f, t3f, t4f, t5f, t6f, t7f) - min(t0f, t1f, t2f, t3f, t4f, t5f, t6f, t7f)
                if mft > tl and mft > 1e-12:
                    r = tl / mft
                    tb0 *= r; tb1 *= r; tb2 *= r
                md = t_slew * step_dt
                d0, d1, d2 = tb0 - ptb0, tb1 - ptb1, tb2 - ptb2
                dn = math.sqrt(d0 * d0 + d1 * d1 + d2 * d2)
                if dn > md and dn > 1e-12:
                    r = md / dn
                    tb0 = ptb0 + d0 * r; tb1 = ptb1 + d1 * r; tb2 = ptb2 + d2 * r
                b0, b1, b2, b3, b4, b5, b6, b7 = fan_t(tb0, tb1, tb2)
                mft = max(b0, b1, b2, b3, b4, b5, b6, b7) - min(b0, b1, b2, b3, b4, b5, b6, b7)
                if mft > tl and mft > 1e-12:
                    r = tl / mft
                    tb0 *= r; tb1 *= r; tb2 *= r
                    b0, b1, b2, b3, b4, b5, b6, b7 = fan_t(tb0, tb1, tb2)
                    mft = tl

                if dist > 1e-6:
                    if (tick % avail_stride) == 0 or filt_avail is None:
                        bdw0, bdw1, bdw2 = -dw0, -dw1, -dw2
                        ix = mq3 * bdw0 - mq1 * bdw2 + mq2 * bdw1
                        iy = mq3 * bdw1 + mq0 * bdw2 - mq2 * bdw0
                        iz = mq3 * bdw2 - mq0 * bdw1 + mq1 * bdw0
                        iw = mq0 * bdw0 + mq1 * bdw1 + mq2 * bdw2
                        bdb0 = ix * mq3 + iw * mq0 + iy * mq2 - iz * mq1
                        bdb1 = iy * mq3 + iw * mq1 + iz * mq0 - ix * mq2
                        bdb2 = iz * mq3 + iw * mq2 + ix * mq1 - iy * mq0
                        ix = qt3 * bdw0 - qt1 * bdw2 + qt2 * bdw1
                        iy = qt3 * bdw1 + qt0 * bdw2 - qt2 * bdw0
                        iz = qt3 * bdw2 - qt0 * bdw1 + qt1 * bdw0
                        iw = qt0 * bdw0 + qt1 * bdw1 + qt2 * bdw2
                        bdt0 = ix * qt3 + iw * qt0 + iy * qt2 - iz * qt1
                        bdt1 = iy * qt3 + iw * qt1 + iz * qt0 - ix * qt2
                        bdt2 = iz * qt3 + iw * qt2 + ix * qt1 - iy * qt0
                        sd = smooth(cls.WRENCH_ROT_NEAR_DIST, cls.WRENCH_ROT_FAR_DIST, dist)
                        ns = 1.0 - (1.0 - cls.WRENCH_ROT_FAR_SCALE) * sd
                        rn = max(smooth(5.0, 16.0, ang_deg), smooth(0.04, 0.10, sp_ang))
                        nr = (1.0 - smooth(0.30, 0.55, dist)) * rn
                        rhs = ns + (1.0 - ns) * nr
                        last_ra = min(
                            avail_fast(bdb0, bdb1, bdb2, b0, b1, b2, b3, b4, b5, b6, b7, rhs),
                            avail_fast(bdt0, bdt1, bdt2, b0, b1, b2, b3, b4, b5, b6, b7, rhs),
                        )
                    ra = last_ra
                    if filt_avail is None or ra < filt_avail:
                        filt_avail = ra
                    else:
                        filt_avail = av_up_keep * filt_avail + av_up_a * ra
                    st = max(smooth(8.0, 25.0, ang_deg), smooth(0.08, 0.25, sp_ang))
                    far_boost = smooth(far_d_near, far_d_far, dist)
                    es = min(0.985, cls.WRENCH_BRAKE_SAFETY + (cls.WRENCH_ROT_BRAKE_SAFETY - cls.WRENCH_BRAKE_SAFETY) * st + far_brk_add * far_boost)
                    ed = (nav_comp + (cls.WRENCH_ROT_NAV_DELAY_COMP - nav_comp) * st) * (1.0 - far_del_rel * far_boost)
                    ab = (filt_avail * es) * inv_m
                    de = dist - ed * (va if va > 0.0 else 0.0)
                    if de < 0.0:
                        de = 0.0
                    v_cap_now = v_near_max + (v_max - v_near_max) * far_boost
                    vs = min(v_cap_now, math.sqrt(2.0 * ab * de), kv_lin * de)
                    if el < cls.WRENCH_START_RAMP_TIME:
                        vai = va if va > 0.0 else 0.0
                        vs = vai + (vs - vai) * smooth(0.0, cls.WRENCH_START_RAMP_TIME, el)
                    vr0, vr1, vr2 = vs * dw0, vs * dw1, vs * dw2
                else:
                    far_boost = 0.0
                    v_cap_now = v_near_max
                    vs = 0.0
                    vr0 = vr1 = vr2 = 0.0

                if dist < cls.WRENCH_HOVER_INT_DIST and sp_ema < cls.WRENCH_HOVER_INT_VEL:
                    ie0 = max(-mx_i, min(mx_i, ie0 + dx * step_dt))
                    ie1 = max(-mx_i, min(mx_i, ie1 + dy * step_dt))
                    ie2 = max(-mx_i, min(mx_i, ie2 + dz * step_dt))
                else:
                    ie0 *= ie_decay; ie1 *= ie_decay; ie2 *= ie_decay
                nbz = 1.0 - smooth(0.65, 1.55, dist)
                ov = smooth(-0.006, 0.020, va - vs)
                ovm = smooth(v_cap_now - 0.015, v_cap_now + 0.015, sp_ema)
                sbr = max(nbz * ov, ovm)
                ag = ka_acc + ka_far_add * far_boost * (1.0 - sbr) + (ka_brk - ka_acc) * sbr
                stm = (1.0 - smooth(0.010, cls.WRENCH_TERM_GAIN_DIST, dist)) * (1.0 - smooth(0.025, 0.065, sp_ema))
                ag += (cls.WRENCH_TERM_ACCEL_GAIN - ag) * stm
                fw0 = ag * (vr0 - ve0) * mass + ki_hov * ie0
                fw1 = ag * (vr1 - ve1) * mass + ki_hov * ie1
                fw2 = ag * (vr2 - ve2) * mass + ki_hov * ie2
                ix = mq3 * fw0 - mq1 * fw2 + mq2 * fw1
                iy = mq3 * fw1 + mq0 * fw2 - mq2 * fw0
                iz = mq3 * fw2 - mq0 * fw1 + mq1 * fw0
                iw = mq0 * fw0 + mq1 * fw1 + mq2 * fw2
                fb0 = ix * mq3 + iw * mq0 + iy * mq2 - iz * mq1
                fb1 = iy * mq3 + iw * mq1 + iz * mq0 - ix * mq2
                fb2 = iz * mq3 + iw * mq2 + ix * mq1 - iy * mq0
                fb0, fb1, fb2 = scale_force_fast(fb0, fb1, fb2, b0, b1, b2, b3, b4, b5, b6, b7, mft)

                sbl = (1.0 - smooth(0.75, 1.65, dist)) * smooth(-0.005, 0.025, va - vs)
                alpf_base = min(0.88, cls.WRENCH_FORCE_LPF_ACCEL + far_lpf_add * far_boost)
                alpf = alpf_base + (cls.WRENCH_FORCE_LPF_BRAKE - alpf_base) * sbl
                fb0 = (1.0 - alpf) * pfb0 + alpf * fb0
                fb1 = (1.0 - alpf) * pfb1 + alpf * fb1
                fb2 = (1.0 - alpf) * pfb2 + alpf * fb2
                sr_base = cls.WRENCH_FORCE_SLEW_ACCEL + far_slew_add * far_boost
                sr = (sr_base + (cls.WRENCH_FORCE_SLEW_BRAKE - sr_base) * sbl) * step_dt
                df0, df1, df2 = fb0 - pfb0, fb1 - pfb1, fb2 - pfb2
                dfn = math.sqrt(df0 * df0 + df1 * df1 + df2 * df2)
                if dfn > sr and dfn > 1e-12:
                    r = sr / dfn
                    fb0 = pfb0 + df0 * r; fb1 = pfb1 + df1 * r; fb2 = pfb2 + df2 * r
                fb0, fb1, fb2 = scale_force_fast(fb0, fb1, fb2, b0, b1, b2, b3, b4, b5, b6, b7, mft)

                if hold_u > 0.0:
                    ease = 1.0 - 0.80 * (hold_u * hold_u * (3.0 - 2.0 * hold_u))
                    fb0 *= ease; fb1 *= ease; fb2 *= ease
                    tb0 *= ease; tb1 *= ease; tb2 *= ease
                pfb0, pfb1, pfb2 = fb0, fb1, fb2
                ptb0, ptb1, ptb2 = tb0, tb1, tb2

                cfb0 += a_act * (fb0 - cfb0); cfb1 += a_act * (fb1 - cfb1); cfb2 += a_act * (fb2 - cfb2)
                ctb0 += a_act * (tb0 - ctb0); ctb1 += a_act * (tb1 - ctb1); ctb2 += a_act * (tb2 - ctb2)
                ix = q3 * cfb0 + q1 * cfb2 - q2 * cfb1
                iy = q3 * cfb1 - q0 * cfb2 + q2 * cfb0
                iz = q3 * cfb2 + q0 * cfb1 - q1 * cfb0
                iw = -q0 * cfb0 - q1 * cfb1 - q2 * cfb2
                fx = ix * q3 - iw * q0 - iy * q2 + iz * q1
                fy = iy * q3 - iw * q1 - iz * q0 + ix * q2
                fz = iz * q3 - iw * q2 - ix * q1 + iy * q0
                v0 += fx * inv_m * step_dt; v1 += fy * inv_m * step_dt; v2 += fz * inv_m * step_dt
                pos0 += v0 * step_dt; pos1 += v1 * step_dt; pos2 += v2 * step_dt
                o0 += ctb0 * inv_i * step_dt; o1 += ctb1 * inv_i * step_dt; o2 += ctb2 * inv_i * step_dt
                om = math.sqrt(o0 * o0 + o1 * o1 + o2 * o2)
                if om > 1e-12:
                    ha = om * step_dt * 0.5
                    s = math.sin(ha) / om
                    dqx, dqy, dqz, dqw = o0 * s, o1 * s, o2 * s, math.cos(ha)
                    nq0 = q3 * dqx + q0 * dqw + q1 * dqz - q2 * dqy
                    nq1 = q3 * dqy - q0 * dqz + q1 * dqw + q2 * dqx
                    nq2 = q3 * dqz + q0 * dqy - q1 * dqx + q2 * dqw
                    nq3 = q3 * dqw - q0 * dqx - q1 * dqy - q2 * dqz
                    qn_d = math.sqrt(nq0 * nq0 + nq1 * nq1 + nq2 * nq2 + nq3 * nq3)
                    q0, q1, q2, q3 = nq0 / qn_d, nq1 / qn_d, nq2 / qn_d, nq3 / qn_d
                el += step_dt
                tick += 1
                ring[ring_i] = (pos0, pos1, pos2, q0, q1, q2, q3, v0, v1, v2, o0, o1, o2)
                ring_i = (ring_i + 1) % delay_n
            else:
                return 999.0
            if total_t >= cutoff:
                return cutoff + 1.0
        return total_t

    def _plan_stage1_selection(self, start_position, start_orientation, remaining,
                               rem_oris, goal, goal_ori):
        """Run instant Stage-1 TSP ordering plus linear-vs-SVD layout classification."""
        count = len(remaining)
        start_costs = [self._pose_leg_time(
            start_position, start_orientation,
            remaining[i]['position'], rem_oris[i], use_wrench=self._wrench_runtime)
            for i in range(count)]
        leg_costs = [[self._pose_leg_time(
            remaining[i]['position'], rem_oris[i],
            remaining[j]['position'], rem_oris[j], use_wrench=self._wrench_runtime)
            for j in range(count)] for i in range(count)]
        end_costs = [
            self._pose_leg_time(
                remaining[i]['position'], rem_oris[i],
                goal['position'], goal_ori, use_wrench=self._wrench_runtime)
            if goal is not None else 0.0
            for i in range(count)
        ]
        fallback_dists = None
        if count > self.EXACT_ROUTE_LIMIT:
            fallback_dists = [[self._distance_between(
                remaining[i]['position'], remaining[j]['position'])
                for j in range(count)] for i in range(count)]
        base_order = self._solve_tsp_order(
            count, start_costs, leg_costs, end_costs, fallback_dists=fallback_dists)
        rem_pos = [item['position'] for item in remaining]
        goal_pos = goal['position'] if goal is not None else None
        svd_data = self._compute_route_svd_basis(start_position, rem_pos, goal_pos)
        route_mode = self._classify_route_mode(svd_data[0], count)
        return base_order, svd_data, route_mode

    @classmethod
    def _refine_route_rollouts(cls, start_pos, start_ori, remaining, rem_oris,
                               goal, goal_ori, base_order, svd_data, route_mode,
                               sim_mode='regular', cancel_event=None, yield_sec=0.0,
                               on_improve=None):
        """Run closed-loop candidate reranking and Or-opt(1,2)+2-opt polish."""
        count = len(remaining)
        rem_pos = [item['position'] for item in remaining]
        goal_pos = goal['position'] if goal is not None else None
        phys_tables = cls._compute_phys_leg_tables(
            start_pos, start_ori, rem_pos, rem_oris, goal_pos, goal_ori)
        cands = cls._generate_route_candidates(
            start_pos, start_ori, remaining, rem_oris,
            goal, goal_ori, base_order, cls.ROUTE_ROLLOUT_CANDIDATES,
            phys_tables=phys_tables, svd_data=svd_data, route_mode=route_mode)

        def should_stop():
            if cancel_event is not None:
                if yield_sec > 0.0:
                    return cancel_event.wait(yield_sec)
                return cancel_event.is_set()
            return False

        best_order = list(cands[0])
        if should_stop():
            return best_order, 0.0, 0.0, True, True

        def items_and_oris(seq):
            items = [remaining[i] for i in seq]
            oris = [rem_oris[i] for i in seq]
            if goal is not None:
                items.append(goal)
                oris.append(goal_ori)
            return items, oris

        ci, co = items_and_oris(best_order)
        curr_sim = cls._fast_simulate_route(start_pos, start_ori, ci, co, sim_mode=sim_mode)
        best_sim = curr_sim
        best_is_base = True
        if on_improve is not None:
            on_improve(best_order, curr_sim, best_sim)

        cutoff = curr_sim if curr_sim >= 900.0 else curr_sim - cls.ROUTE_ROLLOUT_SWITCH_MARGIN
        for cand in cands[1:]:
            if should_stop():
                return best_order, curr_sim, best_sim, best_is_base, True
            ci, co = items_and_oris(cand)
            cand_sim = cls._fast_simulate_route(
                start_pos, start_ori, ci, co, sim_mode=sim_mode, cutoff=cutoff)
            if cand_sim < cutoff:
                best_order = list(cand)
                best_sim = cand_sim
                best_is_base = False
                cutoff = cand_sim
                if on_improve is not None:
                    on_improve(best_order, curr_sim, best_sim)

        if should_stop():
            return best_order, curr_sim, best_sim, best_is_base, True
        pool_nn = list(range(count))
        pos_nn = start_pos
        nn_order = []
        while pool_nn:
            nxt_i = min(pool_nn, key=lambda idx: cls._distance_between(pos_nn, rem_pos[idx]))
            nn_order.append(nxt_i)
            pos_nn = rem_pos[nxt_i]
            pool_nn.remove(nxt_i)
        ci, co = items_and_oris(nn_order)
        nn_sim = cls._fast_simulate_route(
            start_pos, start_ori, ci, co, sim_mode=sim_mode, cutoff=best_sim)
        if nn_sim < best_sim - 1e-6:
            best_order = nn_order
            best_sim = nn_sim
            best_is_base = False
            if on_improve is not None:
                on_improve(best_order, curr_sim, best_sim)

        seen_pol = {tuple(best_order)}
        for _ in range(cls.ROUTE_POLISH_PASSES):
            neigh = []
            for k_len in (1, 2):
                for i in range(count - k_len + 1):
                    seg = best_order[i:i + k_len]
                    rest = best_order[:i] + best_order[i + k_len:]
                    for j in range(len(rest) + 1):
                        cand = rest[:j] + seg + rest[j:]
                        tc = tuple(cand)
                        if tc not in seen_pol:
                            seen_pol.add(tc)
                            neigh.append((cls._route_heuristic_score(
                                cand, start_pos, rem_pos, goal_pos, phys_tables), cand))
            for i in range(count - 1):
                for j in range(i + 2, count + 1):
                    cand = best_order[:i] + list(reversed(best_order[i:j])) + best_order[j:]
                    tc = tuple(cand)
                    if tc not in seen_pol:
                        seen_pol.add(tc)
                        neigh.append((cls._route_heuristic_score(
                            cand, start_pos, rem_pos, goal_pos, phys_tables), cand))
            # Consider swaps of two single checkpoints as well as Or-opt/2-opt.
            for i in range(count - 1):
                for j in range(i + 1, count):
                    cand = list(best_order)
                    cand[i], cand[j] = cand[j], cand[i]
                    tc = tuple(cand)
                    if tc not in seen_pol:
                        seen_pol.add(tc)
                        neigh.append((cls._route_heuristic_score(
                            cand, start_pos, rem_pos, goal_pos, phys_tables), cand))
            neigh.sort(key=lambda pair: (pair[0], pair[1]))
            improved = False
            for _, cand in neigh[:cls.ROUTE_POLISH_TOP_K]:
                if should_stop():
                    return best_order, curr_sim, best_sim, best_is_base, True
                ci, co = items_and_oris(cand)
                csim = cls._fast_simulate_route(
                    start_pos, start_ori, ci, co, sim_mode=sim_mode, cutoff=best_sim)
                if csim < best_sim - 1e-4:
                    best_order = list(cand)
                    best_sim = csim
                    best_is_base = False
                    improved = True
                    if on_improve is not None:
                        on_improve(best_order, curr_sim, best_sim)
            if not improved:
                break
        return best_order, curr_sim, best_sim, best_is_base, False

    @classmethod
    def _screen_seed_route(cls, start_pos, start_ori, remaining, rem_oris,
                           goal, goal_ori, base_order, sim_mode='regular'):
        """Pick the fastest of the cheap TSP seed orders before the first leg."""
        count = len(remaining)
        rem_pos = [item['position'] for item in remaining]
        goal_pos = goal['position'] if goal is not None else None
        phys_tables = cls._compute_phys_leg_tables(
            start_pos, start_ori, rem_pos, rem_oris, goal_pos, goal_ori)
        p_start, p_leg, p_end = phys_tables

        def build_order(cost_fn):
            start_costs = [
                cost_fn(start_pos, start_ori, rem_pos[i], rem_oris[i])
                for i in range(count)
            ]
            leg_costs = [
                [cost_fn(rem_pos[i], rem_oris[i], rem_pos[j], rem_oris[j])
                 if i != j else 0.0 for j in range(count)]
                for i in range(count)
            ]
            end_costs = [
                cost_fn(rem_pos[i], rem_oris[i], goal_pos, goal_ori)
                if goal_pos is not None else 0.0
                for i in range(count)
            ]
            return cls._solve_tsp_order(count, start_costs, leg_costs, end_costs)

        def angle(q1, q2):
            dot = abs(q1[0] * q2[0] + q1[1] * q2[1] +
                      q1[2] * q2[2] + q1[3] * q2[3])
            return 2.0 * math.acos(min(1.0, dot))

        seed_orders = [
            ('pose', list(base_order)),
            ('phys', cls._solve_tsp_order(count, p_start, p_leg, p_end)),
            ('dist', build_order(lambda p1, q1, p2, q2: cls._distance_between(p1, p2))),
            ('iso', build_order(lambda p1, q1, p2, q2: (
                cls._distance_between(p1, p2) / 0.38 + 0.55 * angle(q1, q2)
            ))),
        ]
        seen = set()
        best_order = list(base_order)
        best_sim = float('inf')
        best_objective = float('inf')
        best_label = 'pose'

        def route_objective(order, simulated_time):
            physical_time = p_start[order[0]] + p_end[order[-1]]
            for a, b in zip(order, order[1:]):
                physical_time += p_leg[a][b]
            turn_cost = max(0.0, cls._route_heuristic_score(
                order, start_pos, rem_pos, goal_pos, phys_tables) - physical_time)
            return simulated_time + cls.ROUTE_SMOOTH_TURN_WEIGHT * turn_cost

        for label, order in seed_orders:
            key = tuple(order)
            if key in seen:
                continue
            seen.add(key)
            items = [remaining[i] for i in order]
            oris = [rem_oris[i] for i in order]
            if goal is not None:
                items.append(goal)
                oris.append(goal_ori)
            sim = cls._fast_simulate_route(
                start_pos, start_ori, items, oris, sim_mode=sim_mode)
            objective = route_objective(order, sim)
            if objective < best_objective - 1e-6:
                best_sim = sim
                best_objective = objective
                best_order = list(order)
                best_label = label

        # Polish the winning seed with a bounded set of reversals/reinsertions.
        # This finds smoother, faster orders without running the full rollout search.
        svd_data = cls._compute_route_svd_basis(start_pos, rem_pos, goal_pos)
        rollout_orders = cls._generate_route_candidates(
            start_pos, start_ori, remaining, rem_oris, goal, goal_ori,
            best_order, max(12, cls.ROUTE_ROLLOUT_CANDIDATES),
            phys_tables=phys_tables, svd_data=svd_data,
            route_mode=cls._classify_route_mode(svd_data[0], count))
        polish = [order for order in rollout_orders if tuple(order) not in seen]
        polish.sort(key=lambda order: (
            cls._route_heuristic_score(order, start_pos, rem_pos, goal_pos, phys_tables),
            tuple(order)))
        for order in polish[:cls.ROUTE_INITIAL_POLISH_CANDIDATES]:
            items = [remaining[i] for i in order]
            oris = [rem_oris[i] for i in order]
            if goal is not None:
                items.append(goal)
                oris.append(goal_ori)
            sim = cls._fast_simulate_route(
                start_pos, start_ori, items, oris, sim_mode=sim_mode,
                cutoff=best_sim + 2.0)
            if sim >= best_sim + 2.0:
                continue
            objective = route_objective(order, sim)
            if objective < best_objective - 1e-6:
                best_order = list(order)
                best_sim = sim
                best_objective = objective
                best_label = 'polished'
        return best_order, best_sim, best_label

    @staticmethod
    def _fixed_checkpoint_route(route, goalpoint_id=None):
        """Visit upper ISS targets, then underside targets, then the goal."""
        checkpoint_order = (9, 10, 11, 8, 4, 5, 6, 3, 2, 7, 1)
        by_id = {item['checkpoint_id']: item for item in route}
        ordered = [by_id[checkpoint_id] for checkpoint_id in checkpoint_order
                   if checkpoint_id in by_id and checkpoint_id != goalpoint_id]
        known_ids = set(checkpoint_order)
        other = [item for item in route
                 if item['checkpoint_id'] not in known_ids and
                 item['checkpoint_id'] != goalpoint_id]
        goal = [item for item in route
                if goalpoint_id is not None and item['checkpoint_id'] == goalpoint_id]
        return ordered + other + goal

    def _plan_initial_route(self, checkpoints, goalpoint_id=None, log_route=True):
        """Plan an immediate Stage-1 route (<50 ms) using linear-vs-SVD layout classification."""
        t_start = time.perf_counter()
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
            route_mode = 'linear'
        elif current_position is None:
            rospy.logwarn('Navigation pose not ready; visiting checkpoints by ID')
            route = sorted(remaining, key=lambda item: item['checkpoint_id'])
            route_mode = 'linear'
        else:
            start_orientation = current_orientation or [0.0, 0.0, 0.0, 1.0]
            rem_oris = [self._checkpoint_route_orientation(item) for item in remaining]
            goal_ori = self._checkpoint_route_orientation(goal) if goal is not None else None
            base_order, _, route_mode = self._plan_stage1_selection(
                current_position, start_orientation, remaining, rem_oris, goal, goal_ori)
            planned_order = base_order
            if self._wrench_runtime and len(remaining) >= 4:
                t_screen = time.perf_counter()
                planned_order, best_sim, seed_label = self._screen_seed_route(
                    current_position, start_orientation, remaining, rem_oris,
                    goal, goal_ori, base_order, sim_mode=self._sim_mode)
                self._last_seed_screen = (seed_label, best_sim,
                                          time.perf_counter() - t_screen)
            route = [remaining[index] for index in planned_order]
        if goal is not None:
            route.append(goal)
        route = self._fixed_checkpoint_route(route, goalpoint_id)
        if log_route:
            rospy.loginfo('Stage-1 route [mode=%s, %.1f ms] (%d checkpoints): %s',
                          route_mode, (time.perf_counter() - t_start) * 1000.0,
                          len(route), [item['checkpoint_id'] for item in route])
            if getattr(self, '_last_seed_screen', None) is not None:
                label, sim, screen_s = self._last_seed_screen
                rospy.loginfo('Seed screening: %s seed=%.2f s screen=%.2f s',
                              label, sim, screen_s)
        return route

    def _plan_short_route(self, checkpoints, goalpoint_id=None, log_route=True,
                          start_position=None, start_orientation=None):
        """Plan the shortest closed-loop cycle starting at current/given pose and ending at Goal."""
        if start_position is None:
            with self._state_lock:
                current_position = self._current_position
                current_orientation = self._current_orientation
        else:
            current_position = start_position
            current_orientation = start_orientation

        goal = next((item for item in checkpoints
                     if item['checkpoint_id'] == goalpoint_id), None)
        remaining = [item for item in checkpoints if item is not goal]
        if goalpoint_id is not None and goal is None:
            rospy.logwarn('Goal checkpoint %d is missing from the checkpoint list', goalpoint_id)

        if not remaining:
            route = []
            route_mode = 'linear'
        elif current_position is None:
            rospy.logwarn('Navigation pose not ready; visiting checkpoints by ID')
            route = sorted(remaining, key=lambda item: item['checkpoint_id'])
            route_mode = 'linear'
        else:
            count = len(remaining)
            start_orientation = current_orientation or [0.0, 0.0, 0.0, 1.0]
            rem_oris = [self._checkpoint_route_orientation(item) for item in remaining]
            goal_ori = self._checkpoint_route_orientation(goal) if goal is not None else None
            best_order, svd_data, route_mode = self._plan_stage1_selection(
                current_position, start_orientation, remaining, rem_oris, goal, goal_ori)

            if self._wrench_runtime and count >= 4:
                best_order, curr_sim, best_sim, best_is_base, _ = self._refine_route_rollouts(
                    current_position, start_orientation, remaining, rem_oris,
                    goal, goal_ori, best_order, svd_data, route_mode, sim_mode=self._sim_mode)
                if not best_is_base and log_route:
                    rospy.loginfo('Closed-loop reranker [%s] improved route: %.2f s -> %.2f s',
                                  route_mode, curr_sim, best_sim)

            route = [remaining[index] for index in best_order]

        if goal is not None:
            route.append(goal)
        route = self._fixed_checkpoint_route(route, goalpoint_id)

        if log_route:
            rospy.loginfo('Cycle route [%s] (%d checkpoints): %s', route_mode, len(route),
                          [item['checkpoint_id'] for item in route])
        return route

    @staticmethod
    def _is_action_active_state(state):
        # actionlib SimpleClientGoalState / GoalStatus non-terminal states:
        # PENDING(0), ACTIVE(1), RECALLING(6), PREEMPTING(7)
        return state in (0, 1, 6, 7)

    def _ensure_client_idle(self, name, client, cancel_timeout, reserve=None):
        if not self._is_action_active_state(client.get_state()):
            return True
        rospy.logwarn('%s still has an active/pending goal; waiting for completion before issuing next', name)
        finish_reserve = self.FINISH_RESERVE if reserve is None else reserve
        wait_limit = min(cancel_timeout, max(0.0, self._remaining_time() - finish_reserve))
        if wait_limit > 0.0 and client.wait_for_result(rospy.Duration(wait_limit * 0.5)):
            return True
        client.cancel_goal()
        if wait_limit > 0.0 and client.wait_for_result(rospy.Duration(wait_limit)):
            return True
        rospy.logerr('%s cancellation is still pending; cannot send overlapping goal', name)
        return False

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
        # Match fsm thrust_allocator common-mode subtraction.
        min_f = min(forces)
        if min_f > 0.0:
            forces = [val - min_f for val in forces]
        return forces

    @classmethod
    def _available_axis_force(cls, dir_body, torque_body, headroom_scale=1.0):
        t_scaled = (
            torque_body[0] * headroom_scale,
            torque_body[1] * headroom_scale,
            torque_body[2] * headroom_scale,
        )
        lo = 0.0
        hi = 0.19
        for _ in range(18):
            mid = 0.5 * (lo + hi)
            f_try = (dir_body[0] * mid, dir_body[1] * mid, dir_body[2] * mid)
            if max(cls._fan_forces(f_try, t_scaled)) <= cls.WRENCH_FAN_TOTAL_LIMIT:
                lo = mid
            else:
                hi = mid
        return max(0.01, lo)

    @classmethod
    def _scale_force_for_fan_limit(cls, force_body, torque_body):
        if max(cls._fan_forces(force_body, torque_body)) <= cls.WRENCH_FAN_TOTAL_LIMIT:
            return force_body
        if max(cls._fan_forces((0.0, 0.0, 0.0), torque_body)) >= cls.WRENCH_FAN_TOTAL_LIMIT:
            return (0.0, 0.0, 0.0)
        lo = 0.0
        hi = 1.0
        for _ in range(18):
            mid = 0.5 * (lo + hi)
            f_try = (force_body[0] * mid, force_body[1] * mid, force_body[2] * mid)
            if max(cls._fan_forces(f_try, torque_body)) <= cls.WRENCH_FAN_TOTAL_LIMIT:
                lo = mid
            else:
                hi = mid
        return (force_body[0] * lo, force_body[1] * lo, force_body[2] * lo)

    @classmethod
    def _max_axis_torque(cls, axis_body):
        max_t = max(cls._fan_forces((0.0, 0.0, 0.0), axis_body))
        return 0.026 / max_t if max_t > 1e-9 else 0.005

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
                is_standby = (self._ctl_status == CtlStatusType.STAND_BY)
            if is_standby:
                time.sleep(0.04)
                return True
            time.sleep(0.02)
        with self._state_lock:
            return self._ctl_status in (None, CtlStatusType.STAND_BY)

    def _move_to_pose_wrench(self, checkpoint_id, target_position, aimed_orientation,
                             timeout, score_checkpoint=None):
        """Translate and align camera simultaneously using linear PD control on /ctl/wrench."""
        if not self._ensure_wrench_standby():
            rospy.logwarn('Could not confirm ctl_only STAND_BY; switching to /ctl/command mode')
            self._wrench_runtime = False
            return None

        target_pos = (float(target_position[0]), float(target_position[1]), float(target_position[2]))
        q_goal_static = self._normalize_quaternion(aimed_orientation)
        pos_tol = self.WRENCH_POS_TOL
        soft_pos_limit = max(pos_tol, self.WRENCH_SOFT_POS_TOL)
        proj_pos_limit = max(pos_tol * 1.16, 0.076)
        soft_proj_limit = max(proj_pos_limit, self.WRENCH_SOFT_PROJ_TOL)
        att_tol_deg = self.WRENCH_ATT_TOL_DEG
        soft_att_tol_deg = self.WRENCH_SOFT_ANG_TOL_DEG
        marker_pos = None
        ref_q = q_goal_static
        cent_limit = None
        roll_limit = None
        soft_cent_limit = None
        soft_roll_limit = None
        band_pos_limit = pos_tol
        band_att_tol_deg = att_tol_deg
        band_cent_limit = None
        band_roll_limit = None
        if score_checkpoint is not None:
            dist_bands = score_checkpoint.get('distance_bands') or []
            if dist_bands:
                pos_tol = min(pos_tol, dist_bands[0][0] * 0.68)
                soft_pos_limit = min(soft_pos_limit, dist_bands[0][0] * 0.72)
                proj_pos_limit = min(proj_pos_limit, dist_bands[0][0] * 0.76)
                soft_proj_limit = min(soft_proj_limit, dist_bands[0][0] * 0.80)
                band_pos_limit = max(pos_tol, dist_bands[0][0] * self.WRENCH_BAND_POS_FACTOR)
            if self._sim_mode != 'beginners':
                marker_pos = score_checkpoint.get('marker_position')
                if score_checkpoint.get('quaternion') is not None:
                    ref_q = self._normalize_quaternion(score_checkpoint['quaternion'])
                cent_bands = score_checkpoint.get('centering_bands') or []
                roll_bands = score_checkpoint.get('roll_bands') or []
                if cent_bands:
                    att_tol_deg = min(self.WRENCH_ATT_TOL_DEG, cent_bands[0][0] * 0.68)
                    soft_att_tol_deg = min(soft_att_tol_deg, cent_bands[0][0] * 0.72)
                    cent_limit = cent_bands[0][0] * 0.66
                    soft_cent_limit = min(self.WRENCH_SOFT_CRIT_TOL_DEG, cent_bands[0][0] * 0.70)
                    band_cent_limit = cent_bands[0][0] * self.WRENCH_BAND_ATT_FACTOR
                    band_att_tol_deg = max(band_att_tol_deg, min(
                        self.WRENCH_BAND_ATT_DEG_CAP, band_cent_limit))
                if roll_bands:
                    att_tol_deg = min(
                        att_tol_deg if cent_bands else self.WRENCH_ATT_TOL_DEG,
                        roll_bands[0][0] * 0.68,
                    )
                    soft_att_tol_deg = min(soft_att_tol_deg, roll_bands[0][0] * 0.72)
                    roll_limit = roll_bands[0][0] * 0.66
                    soft_roll_limit = min(self.WRENCH_SOFT_CRIT_TOL_DEG, roll_bands[0][0] * 0.70)
                    band_roll_limit = roll_bands[0][0] * self.WRENCH_BAND_ATT_FACTOR
                    band_att_tol_deg = max(band_att_tol_deg, min(
                        self.WRENCH_BAND_ATT_DEG_CAP, band_roll_limit))
        band_att_tol_deg = min(band_att_tol_deg, max(att_tol_deg, self.WRENCH_BAND_ATT_DEG_CAP))
        band_pos_limit = max(band_pos_limit, pos_tol)

        rospy.loginfo(
            'Moving robot to checkpoint %d via simultaneous linear /ctl/wrench (timeout=%.1f s)',
            checkpoint_id, timeout)
        start_sim = self._now_sec()
        deadline = start_sim + max(0.0, timeout)
        soft_deadline = start_sim + max(2.0, timeout * 0.85)
        wall_deadline = time.monotonic() + max(120.0, timeout * 20.0)
        stable_since = None
        soft_stable_since = None
        band_since = None
        int_err = [0.0, 0.0, 0.0]
        v_ema = None
        filt_avail = None
        prev_fb = [0.0, 0.0, 0.0]
        prev_tb = [0.0, 0.0, 0.0]
        last_sim = start_sim
        try:
            while not rospy.is_shutdown() and self._now_sec() < deadline and time.monotonic() < wall_deadline:
                now = self._now_sec()
                step_dt = max(0.01, min(0.20, now - last_sim)) if now > last_sim else self.WRENCH_CONTROL_DT
                last_sim = now
                elapsed = now - start_sim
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
                    prev_fb = [0.0, 0.0, 0.0]
                    prev_tb = [0.0, 0.0, 0.0]
                    filt_avail = None
                    time.sleep(self.WRENCH_CONTROL_DT)
                    continue

                q_m = self._normalize_quaternion(ori)
                q_m_conj = (-q_m[0], -q_m[1], -q_m[2], q_m[3])

                dx = target_pos[0] - pos[0]
                dy = target_pos[1] - pos[1]
                dz = target_pos[2] - pos[2]
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)
                speed_lin = math.sqrt(vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2])
                if v_ema is None:
                    v_ema = [vel[0], vel[1], vel[2]]
                else:
                    ema_a = self.WRENCH_VEL_EMA_ALPHA
                    v_ema = [
                        (1.0 - ema_a) * v_ema[0] + ema_a * vel[0],
                        (1.0 - ema_a) * v_ema[1] + ema_a * vel[1],
                        (1.0 - ema_a) * v_ema[2] + ema_a * vel[2],
                    ]
                speed_ema = math.sqrt(v_ema[0] * v_ema[0] + v_ema[1] * v_ema[1] + v_ema[2] * v_ema[2])

                in_score_band = True
                in_soft_score_band = True
                in_band_score = True
                if marker_pos is not None and (
                        cent_limit is not None or roll_limit is not None or
                        soft_cent_limit is not None or soft_roll_limit is not None or
                        band_cent_limit is not None or band_roll_limit is not None):
                    view_axis = self._unit_vector([
                        marker_pos[axis] - pos[axis] for axis in range(3)])
                    if (cent_limit is not None or soft_cent_limit is not None or
                            band_cent_limit is not None):
                        cam_fwd = self._unit_vector(self._rotate_vector([1.0, 0.0, 0.0], q_m))
                        cent_err = self._vector_angle_deg(cam_fwd, view_axis)
                        if cent_limit is not None and cent_err > cent_limit:
                            in_score_band = False
                        if soft_cent_limit is not None and cent_err > soft_cent_limit:
                            in_soft_score_band = False
                        if band_cent_limit is not None and cent_err > band_cent_limit:
                            in_band_score = False
                    if (roll_limit is not None or soft_roll_limit is not None or
                            band_roll_limit is not None):
                        roll_err = abs(
                            (self._twist_angle_deg(q_m, view_axis) -
                             self._twist_angle_deg(ref_q, view_axis) + 180.0) % 360.0 - 180.0
                        )
                        if roll_limit is not None and roll_err > roll_limit:
                            in_score_band = False
                        if soft_roll_limit is not None and roll_err > soft_roll_limit:
                            in_soft_score_band = False
                        if band_roll_limit is not None and roll_err > band_roll_limit:
                            in_band_score = False

                q_goal = q_goal_static
                # Compute attitude torque FIRST so translation knows exact remaining fan headroom.
                dot_q = sum(q_goal[i] * q_m[i] for i in range(4))
                q_target = [-v for v in q_goal] if dot_q < 0.0 else q_goal
                q_target_conj = (-q_target[0], -q_target[1], -q_target[2], q_target[3])
                qe = self._quaternion_multiply(q_target_conj, q_m)
                if qe[3] < 0.0:
                    qe = [-v for v in qe]
                sin_half = math.sqrt(qe[0] * qe[0] + qe[1] * qe[1] + qe[2] * qe[2])
                theta = 2.0 * math.atan2(sin_half, qe[3])
                ang_deg = math.degrees(theta)
                speed_ang = math.sqrt(omega[0] * omega[0] + omega[1] * omega[1] + omega[2] * omega[2])
                dir_world = (dx / dist, dy / dist, dz / dist) if dist > 1e-6 else (0.0, 0.0, 0.0)
                v_along = v_ema[0] * dir_world[0] + v_ema[1] * dir_world[1] + v_ema[2] * dir_world[2]

                # Smooth C1 torque-limit blending: conservative far/braking, early boost on rotation-bound legs,
                # and high close-hover torque only once nearly stationary so braking headroom is preserved.
                s_far = self._smoothstep(0.40, 0.70, dist) * (1.0 - self._smoothstep(120.0, 150.0, ang_deg))
                safe_to_boost = (
                    (1.0 - self._smoothstep(0.016, 0.036, speed_ema)) *
                    (1.0 - self._smoothstep(0.014, 0.032, max(0.0, v_along)))
                )
                s_close = (1.0 - self._smoothstep(0.08, 0.22, dist)) * safe_to_boost
                base_tl = self.WRENCH_FAN_TORQUE_LIMIT + (
                    self.WRENCH_FAN_CLOSE_TORQUE_LIMIT - self.WRENCH_FAN_TORQUE_LIMIT) * s_close
                base_tl = base_tl + (self.WRENCH_FAN_FAR_TORQUE_LIMIT - base_tl) * s_far
                t_tr_e = 2.0 * math.sqrt(max(0.02, dist) / 0.036)
                t_rot_e = theta / 0.38 + 0.6
                urgency = (
                    self._smoothstep(0.75, 1.25, t_rot_e / max(0.4, t_tr_e)) *
                    max(self._smoothstep(15.0, 50.0, ang_deg), self._smoothstep(0.14, 0.28, speed_ang))
                )
                not_braking = (
                    self._smoothstep(0.45, 0.75, dist) *
                    (1.0 - self._smoothstep(0.12, 0.20, max(0.0, v_along)))
                )
                boost_e = urgency * max(safe_to_boost, not_braking)
                base_tl = base_tl + max(0.0, self.WRENCH_FAN_ROT_BOOST_TORQUE_LIMIT - base_tl) * boost_e
                s_brake = (
                    (1.0 - self._smoothstep(0.24, 0.42, dist)) *
                    self._smoothstep(0.08, 0.15, dist) *
                    self._smoothstep(0.03, 0.075, v_along) *
                    (1.0 - max(self._smoothstep(6.0, 18.0, ang_deg), self._smoothstep(0.12, 0.24, speed_ang)))
                )
                torque_limit = base_tl + (self.WRENCH_FAN_BRAKE_TORQUE_LIMIT - base_tl) * s_brake
                t_slew_now = self.WRENCH_TORQUE_SLEW + (
                    self.WRENCH_CLOSE_TORQUE_SLEW - self.WRENCH_TORQUE_SLEW) * s_close

                if sin_half > 1e-7:
                    err_axis = (-qe[0] / sin_half, -qe[1] / sin_half, -qe[2] / sin_half)
                    omega_toward = -(omega[0] * err_axis[0] + omega[1] * err_axis[1] + omega[2] * err_axis[2])
                    theta_eff = max(0.0, theta - self.WRENCH_ROT_LAG_COMP * max(0.0, omega_toward))
                    alpha_avail = (self._max_axis_torque(err_axis) *
                                   (torque_limit / 0.026) * self.WRENCH_ROT_ALPHA_FACTOR) / self.BODY_INERTIA
                    w_speed = min(
                        self.ANGULAR_MAX_SPEED,
                        math.sqrt(2.0 * alpha_avail * theta_eff),
                        self.ANGULAR_RATE_GAIN * theta_eff,
                    )
                    wc = (w_speed * err_axis[0], w_speed * err_axis[1], w_speed * err_axis[2])
                else:
                    wc = (0.0, 0.0, 0.0)

                t_scale = self.ANGULAR_TORQUE_GAIN * self.BODY_INERTIA
                t_body = [
                    t_scale * (wc[0] - omega[0]),
                    t_scale * (wc[1] - omega[1]),
                    t_scale * (wc[2] - omega[2]),
                ]
                fj_t = self._fan_forces((0.0, 0.0, 0.0), t_body)
                max_fj_t = max(fj_t)
                if max_fj_t > torque_limit:
                    ratio_t = torque_limit / max_fj_t
                    t_body = [val * ratio_t for val in t_body]
                t_body = self._slew_limit_vec3(t_body, prev_tb, t_slew_now * step_dt)
                fj_t = self._fan_forces((0.0, 0.0, 0.0), t_body)
                max_fj_t = max(fj_t)
                if max_fj_t > torque_limit and max_fj_t > 1e-12:
                    ratio_t = torque_limit / max_fj_t
                    t_body = [val * ratio_t for val in t_body]

                # Latency-compensated braking using worst of current and target orientations.
                if dist > 1e-6:
                    brake_dir_world = (-dir_world[0], -dir_world[1], -dir_world[2])
                    brake_dir_body = self._rotate_vector(brake_dir_world, q_m_conj)
                    brake_dir_target = self._rotate_vector(brake_dir_world, q_target_conj)
                    s_dist = self._smoothstep(self.WRENCH_ROT_NEAR_DIST, self.WRENCH_ROT_FAR_DIST, dist)
                    nom_scale = 1.0 - (1.0 - self.WRENCH_ROT_FAR_SCALE) * s_dist
                    rot_need = max(
                        self._smoothstep(5.0, 16.0, ang_deg),
                        self._smoothstep(0.04, 0.10, speed_ang),
                    )
                    near_rot = (1.0 - self._smoothstep(0.30, 0.55, dist)) * rot_need
                    rot_headroom_scale = nom_scale + (1.0 - nom_scale) * near_rot

                    raw_avail = min(
                        self._available_axis_force(brake_dir_body, t_body, rot_headroom_scale),
                        self._available_axis_force(brake_dir_target, t_body, rot_headroom_scale),
                    )
                    # Filter upward headroom slowly so zero-crossings of t_body do not pulse v_speed mid-brake.
                    if filt_avail is None or raw_avail < filt_avail:
                        filt_avail = raw_avail
                    else:
                        up_a = self.WRENCH_AVAIL_UP_ALPHA
                        filt_avail = (1.0 - up_a) * filt_avail + up_a * raw_avail
                    # Rotation-aware braking: push higher braking when aligned, keep margin while turning.
                    s_turning = max(
                        self._smoothstep(8.0, 25.0, ang_deg),
                        self._smoothstep(0.08, 0.25, speed_ang),
                    )
                    far_boost = self._smoothstep(
                        self.WRENCH_FAR_BOOST_NEAR_DIST, self.WRENCH_FAR_BOOST_FAR_DIST, dist)
                    eff_safety = min(
                        0.985,
                        self.WRENCH_BRAKE_SAFETY + (
                            self.WRENCH_ROT_BRAKE_SAFETY - self.WRENCH_BRAKE_SAFETY) * s_turning +
                        self.WRENCH_FAR_BRAKE_SAFETY_BOOST * far_boost,
                    )
                    eff_delay = (
                        self.WRENCH_NAV_DELAY_COMP + (
                            self.WRENCH_ROT_NAV_DELAY_COMP - self.WRENCH_NAV_DELAY_COMP) * s_turning
                    ) * (1.0 - self.WRENCH_FAR_DELAY_RELAX * far_boost)
                    a_brake = (filt_avail * eff_safety) / self.BODY_MASS
                    d_eff = max(0.0, dist - eff_delay * max(0.0, v_along))
                    v_cap_now = self.WRENCH_LINEAR_NEAR_MAX_SPEED + (
                        self.LINEAR_MAX_SPEED - self.WRENCH_LINEAR_NEAR_MAX_SPEED) * far_boost
                    v_speed = min(
                        v_cap_now,
                        math.sqrt(2.0 * a_brake * d_eff),
                        self.LINEAR_VELOCITY_GAIN * d_eff,
                    )
                    if elapsed < self.WRENCH_START_RAMP_TIME:
                        ramp_s = self._smoothstep(0.0, self.WRENCH_START_RAMP_TIME, elapsed)
                        v_along_init = max(0.0, v_along)
                        v_speed = v_along_init + (v_speed - v_along_init) * ramp_s
                    v_ref = (v_speed * dir_world[0], v_speed * dir_world[1], v_speed * dir_world[2])
                else:
                    far_boost = 0.0
                    v_cap_now = self.WRENCH_LINEAR_NEAR_MAX_SPEED
                    v_speed = 0.0
                    v_ref = (0.0, 0.0, 0.0)

                if dist < self.WRENCH_HOVER_INT_DIST and speed_ema < self.WRENCH_HOVER_INT_VEL:
                    max_i = self.WRENCH_HOVER_INT_LIMIT / max(1e-6, self.WRENCH_HOVER_KI)
                    int_err = [
                        max(-max_i, min(max_i, int_err[0] + dx * step_dt)),
                        max(-max_i, min(max_i, int_err[1] + dy * step_dt)),
                        max(-max_i, min(max_i, int_err[2] + dz * step_dt)),
                    ]
                else:
                    int_err = [int_err[0] * 0.85, int_err[1] * 0.85, int_err[2] * 0.85]

                near_brake_zone = 1.0 - self._smoothstep(0.65, 1.55, dist)
                over_v = self._smoothstep(-0.006, 0.020, v_along - v_speed)
                over_vmax = self._smoothstep(
                    v_cap_now - 0.015, v_cap_now + 0.015, speed_ema)
                s_br = max(near_brake_zone * over_v, over_vmax)
                accel_gain = (
                    self.LINEAR_ACCEL_GAIN +
                    self.WRENCH_FAR_ACCEL_GAIN_BOOST * far_boost * (1.0 - s_br) +
                    (self.LINEAR_BRAKE_ACCEL_GAIN - self.LINEAR_ACCEL_GAIN) * s_br
                )
                # Taper feedback gain near rest so 0.1s nav delay never induces terminal chatter.
                s_term = ((1.0 - self._smoothstep(0.010, self.WRENCH_TERM_GAIN_DIST, dist)) *
                          (1.0 - self._smoothstep(0.025, 0.065, speed_ema)))
                accel_gain = accel_gain + (self.WRENCH_TERM_ACCEL_GAIN - accel_gain) * s_term

                a_cmd = (
                    accel_gain * (v_ref[0] - v_ema[0]),
                    accel_gain * (v_ref[1] - v_ema[1]),
                    accel_gain * (v_ref[2] - v_ema[2]),
                )
                f_world = (
                    a_cmd[0] * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[0],
                    a_cmd[1] * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[1],
                    a_cmd[2] * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[2],
                )
                f_body = list(self._scale_force_for_fan_limit(
                    self._rotate_vector(f_world, q_m_conj), t_body))

                s_br_lpf = (1.0 - self._smoothstep(0.75, 1.65, dist)) * self._smoothstep(
                    -0.005, 0.025, v_along - v_speed)
                a_lpf_base = min(0.88, self.WRENCH_FORCE_LPF_ACCEL + self.WRENCH_FAR_LPF_BOOST * far_boost)
                a_lpf = a_lpf_base + (self.WRENCH_FORCE_LPF_BRAKE - a_lpf_base) * s_br_lpf
                f_body = [(1.0 - a_lpf) * prev_fb[i] + a_lpf * f_body[i] for i in range(3)]
                slew_base = self.WRENCH_FORCE_SLEW_ACCEL + self.WRENCH_FAR_SLEW_BOOST * far_boost
                slew_rate = slew_base + (self.WRENCH_FORCE_SLEW_BRAKE - slew_base) * s_br_lpf
                f_body = list(self._scale_force_for_fan_limit(
                    self._slew_limit_vec3(f_body, prev_fb, slew_rate * step_dt), t_body))

                proj_dx = (pos[0] + v_ema[0] * self.WRENCH_NAV_DELAY_COMP) - target_pos[0]
                proj_dy = (pos[1] + v_ema[1] * self.WRENCH_NAV_DELAY_COMP) - target_pos[1]
                proj_dz = (pos[2] + v_ema[2] * self.WRENCH_NAV_DELAY_COMP) - target_pos[2]
                dist_proj = math.sqrt(proj_dx * proj_dx + proj_dy * proj_dy + proj_dz * proj_dz)

                now = self._now_sec()
                in_band = (
                    dist <= band_pos_limit and ang_deg <= band_att_tol_deg and
                    in_band_score and
                    speed_ema <= self.WRENCH_BAND_VEL_TOL and
                    speed_ang <= self.WRENCH_BAND_OMEGA_TOL
                )
                if in_band:
                    if band_since is None:
                        band_since = now
                else:
                    band_since = None
                in_main_hold = (
                    dist <= pos_tol and dist_proj <= proj_pos_limit and
                    ang_deg <= att_tol_deg and in_score_band and
                    speed_ema <= self.WRENCH_VEL_TOL and speed_ang <= self.WRENCH_OMEGA_TOL
                )
                in_soft_hold = (
                    now >= soft_deadline and dist <= soft_pos_limit and
                    dist_proj <= soft_proj_limit and
                    ang_deg <= soft_att_tol_deg and in_soft_score_band and
                    speed_ema <= self.WRENCH_SOFT_VEL_TOL and
                    speed_ang <= self.WRENCH_SOFT_OMEGA_TOL
                )
                need_hold = self.WRENCH_HOLD_TIME
                hold_u = 0.0
                if in_main_hold:
                    if stable_since is None:
                        stable_since = now
                    fast_centered = (
                        dist <= pos_tol * 0.72 and
                        dist_proj <= proj_pos_limit * 0.72 and
                        ang_deg <= att_tol_deg * 0.75 and
                        speed_ema <= self.WRENCH_FAST_VEL_TOL
                    )
                    need_hold = self.WRENCH_FAST_HOLD_TIME if fast_centered else self.WRENCH_HOLD_TIME
                    hold_u = min(1.0, (now - stable_since + step_dt) / max(0.05, need_hold))
                else:
                    stable_since = None

                if in_soft_hold:
                    if soft_stable_since is None:
                        soft_stable_since = now
                    hold_u = max(
                        hold_u,
                        min(1.0, (now - soft_stable_since + step_dt) / max(0.05, self.WRENCH_SOFT_HOLD_TIME)),
                    )
                else:
                    soft_stable_since = None

                if hold_u > 0.0:
                    ease = 1.0 - 0.80 * (hold_u * hold_u * (3.0 - 2.0 * hold_u))
                    f_body = [val * ease for val in f_body]
                    t_body = [val * ease for val in t_body]
                prev_fb = f_body
                prev_tb = list(t_body)
                self._publish_wrench(f_body, t_body)

                if in_main_hold and stable_since is not None and now - stable_since >= need_hold:
                    self._publish_zero_wrench()
                    return True
                if (in_main_hold and stable_since is not None and band_since is not None and
                        now - band_since >= self.WRENCH_HOLD_TIME and
                        now - stable_since >= self.WRENCH_BAND_STRICT_MIN_HOLD):
                    self._publish_zero_wrench()
                    return True
                if in_soft_hold and soft_stable_since is not None and now - soft_stable_since >= self.WRENCH_SOFT_HOLD_TIME:
                    rospy.loginfo('Checkpoint %d soft-settled inside scoring band (dist=%.3f m v=%.3f m/s)',
                                  checkpoint_id, dist, speed_ema)
                    self._publish_zero_wrench()
                    return True

                time.sleep(self.WRENCH_CONTROL_DT)

            rospy.logerr('Linear wrench movement to checkpoint %d timed out', checkpoint_id)
            return False
        finally:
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

    def _move_to_checkpoint(self, checkpoint, timeout=None, is_goal=False):
        return self._move_to_pose(
            checkpoint['checkpoint_id'],
            checkpoint['position'],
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
            is_goal = self._passing_goal or (
                self._goalpoint_id is not None and checkpoint_id == self._goalpoint_id
            )
        finish_reserve = 3.0 if is_goal else self.FINISH_RESERVE
        if not self._wait_for_server('/event/checkpoint_passed', self._checkpoint_client.wait_for_server,
                                     reserve=finish_reserve,
                                     max_wait=self.CHECKPOINT_EVENT_RESERVE):
            return False
        if not self._ensure_client_idle(
                '/event/checkpoint_passed', self._checkpoint_client,
                self.CHECKPOINT_CANCEL_TIMEOUT, reserve=finish_reserve):
            with self._state_lock:
                self._checkpoint_safe = False
            return False
        goal = CheckpointPassedGoal(checkpoint_id=checkpoint_id)
        with self._state_lock:
            self._checkpoint_safe = False
        self._checkpoint_client.send_goal(goal)
        timeout = min(self.CHECKPOINT_TIMEOUT,
                      max(0.0, self._remaining_time() - finish_reserve))
        if timeout <= 0.0 or not self._checkpoint_client.wait_for_result(rospy.Duration(timeout)):
            rospy.logerr('Checkpoint evaluation timed out for checkpoint %d', checkpoint_id)
            self._checkpoint_client.cancel_goal()
            cancel_timeout = min(self.CHECKPOINT_CANCEL_TIMEOUT,
                                 max(0.0, self._remaining_time() - finish_reserve))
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
        # A low score is still a completed checkpoint event. Keep going so one
        # imperfect pass does not prevent scoring the remaining checkpoints.
        rospy.loginfo('Checkpoint %d event accepted=%s message=%s',
                      checkpoint_id, result.success, result.message)
        return True

    def _start_async_route_refiner(self, checkpoints, goalpoint_id):
        """Refine full route from start pose with cp0 fixed while flying Leg 1."""
        if not self._wrench_runtime or len(checkpoints) < 2:
            return None
        with self._state_lock:
            start_pos = list(self._current_position) if self._current_position is not None else None
            start_ori = list(self._current_orientation or [0.0, 0.0, 0.0, 1.0])
        if start_pos is None:
            return None

        cp0 = checkpoints[0]
        goal = next((item for item in checkpoints
                     if item['checkpoint_id'] == goalpoint_id), None)
        remaining = [item for item in checkpoints if item is not goal]
        if len(remaining) < 4 or cp0['checkpoint_id'] == goalpoint_id:
            return None
        cp0_idx = next((idx for idx, item in enumerate(remaining)
                        if item['checkpoint_id'] == cp0['checkpoint_id']), None)
        if cp0_idx is None:
            return None

        rem_oris = [self._checkpoint_route_orientation(item) for item in remaining]
        goal_ori = self._checkpoint_route_orientation(goal) if goal is not None else None
        cancel_ev = threading.Event()
        lock = threading.Lock()
        state = {
            'best_route': None,
            'mode': 'linear',
            'curr_sim': 0.0,
            'best_sim': float('inf'),
            'wall_start': time.perf_counter(),
            'sim_start': self._now_sec(),
        }
        with self._state_lock:
            self._refine_cancel = cancel_ev

        def build_pending_route(seq):
            rt = [remaining[idx] for idx in seq[1:]]
            if goal is not None:
                rt.append(goal)
            return rt

        def worker():
            t0 = time.perf_counter()
            try:
                base_order, svd_data, route_mode = self._plan_stage1_selection(
                    start_pos, start_ori, remaining, rem_oris, goal, goal_ori)
                if cancel_ev.is_set():
                    return

                def on_improve(seq, curr_sim, cand_sim):
                    if not seq or seq[0] != cp0_idx:
                        return
                    with lock:
                        if cand_sim >= state['best_sim']:
                            return
                        state['best_route'] = build_pending_route(seq)
                        state['mode'] = route_mode
                        state['curr_sim'] = curr_sim
                        state['best_sim'] = cand_sim

                best_order, curr_sim, best_sim, _, cancelled = self._refine_route_rollouts(
                    start_pos, start_ori, remaining, rem_oris, goal, goal_ori,
                    base_order, svd_data, route_mode, sim_mode=self._sim_mode,
                    cancel_event=cancel_ev, yield_sec=0.0005, on_improve=on_improve)
                if not cancelled:
                    if best_order and best_order[0] != cp0_idx:
                        proj = [cp0_idx] + [idx for idx in best_order if idx != cp0_idx]
                        ci = [remaining[idx] for idx in proj] + ([goal] if goal is not None else [])
                        co = [rem_oris[idx] for idx in proj] + ([goal_ori] if goal is not None else [])
                        with lock:
                            cur_best_cp0 = state['best_sim']
                        proj_sim = self._fast_simulate_route(
                            start_pos, start_ori, ci, co,
                            sim_mode=self._sim_mode, cutoff=cur_best_cp0)
                        if proj_sim < cur_best_cp0 - 1e-4:
                            on_improve(proj, curr_sim, proj_sim)
                    with lock:
                        log_best = state['best_sim']
                        log_rt = list(state['best_route']) if state['best_route'] else []
                    rospy.loginfo('Background Stage-2 [%s, %.2f s] route (%.2f s -> %.2f s): %s',
                                  route_mode, time.perf_counter() - t0, curr_sim, log_best,
                                  [item['checkpoint_id'] for item in log_rt])
            except Exception as exc:
                rospy.logwarn('Background Stage-2 refinement skipped: %s', exc)

        thread = threading.Thread(target=worker, daemon=True)
        thread.start()
        return {'thread': thread, 'cancel': cancel_ev, 'lock': lock, 'state': state}

    def _stop_async_route_refiner(self, refiner, join_timeout=0.5):
        if refiner is None:
            return None
        refiner['cancel'].set()
        if refiner['thread'].is_alive():
            refiner['thread'].join(timeout=join_timeout)
        with self._state_lock:
            if self._refine_cancel is refiner['cancel']:
                self._refine_cancel = None
        return None

    def _consume_async_route_refiner(self, refiner, pending, goalpoint_id):
        """Join or stop Stage-2 refiner after Leg 1 and adopt refined pending route if valid."""
        if refiner is None:
            return pending
        if refiner['thread'].is_alive():
            leg1_wall = time.perf_counter() - refiner['state']['wall_start']
            leg1_sim = self._now_sec() - refiner['state']['sim_start']
            # In fast-forward simulation (>>1x real-time), let the planner finish so routes stay exact.
            wait_sec = 0.25 if (leg1_sim >= 3.0 and leg1_wall < 0.8) else 0.04
            refiner['thread'].join(timeout=wait_sec)
        self._stop_async_route_refiner(refiner, join_timeout=0.25)
        with refiner['lock']:
            refined = refiner['state']['best_route']
        if not refined:
            return pending
        if sorted(item['checkpoint_id'] for item in refined) != sorted(
                item['checkpoint_id'] for item in pending):
            return pending
        if (goalpoint_id is not None and
                any(item['checkpoint_id'] == goalpoint_id for item in pending) and
                refined[-1]['checkpoint_id'] != goalpoint_id):
            return pending
        return self._fixed_checkpoint_route(list(refined), goalpoint_id)

    def _run_mission(self):
        self._mission_started_at = None
        if not self._wait_for_navigation():
            raise RuntimeError('navigation is not ready')
        if not self._wait_for_server('/ctl/command', self._command_client.wait_for_server,
                                     reserve=self.FINISH_RESERVE):
            raise RuntimeError('movement controller is unavailable')
        if not self._wait_for_server('/event/checkpoint_passed',
                                     self._checkpoint_client.wait_for_server,
                                     reserve=self.FINISH_RESERVE):
            raise RuntimeError('checkpoint evaluator is unavailable')
        pre_timeout = min(10.0, self._remaining_time() - self.FINISH_RESERVE)
        if pre_timeout <= 0.0:
            raise RuntimeError('mission deadline reached before mission start')
        rospy.wait_for_service('/event/mission_start', timeout=pre_timeout)
        rospy.wait_for_service('/mission/get_checkpoints', timeout=pre_timeout)
        if self._wrench_runtime and not self._ensure_wrench_standby():
            rospy.logwarn('Could not pre-arm ctl_only STAND_BY before mission start; using /ctl/command fallback')
            self._wrench_runtime = False

        # Start the five-minute budget with the simulator's mission-start event.
        self._mission_started_at = self._now_sec()
        if not self._notify_mission_start():
            raise RuntimeError('mission start was rejected')

        checkpoints = self._get_checkpoint_targets(fast_start=True)
        rospy.loginfo('Route estimate=%.1f s wrench=%s v_max=%.2f w_max=%.2f '
                      'trans_a=%.3f rot_a=%.3f settle=%.1f s; move scale=%.2f timeout=[%.1f, %.1f] s '
                      'cancel=%.1f s; retries move=%d score=%d slack=%.1f s margin=%.2f; '
                      'event reserve=%.1f s finish reserve=%.1f s',
                      self._estimate_route_time(checkpoints, use_rollout=False),
                      self.USE_WRENCH_CONTROL,
                      self.LINEAR_MAX_SPEED, self.ANGULAR_MAX_SPEED,
                      self.TRANS_ACCEL_EFF, self.ROT_ACCEL_EFF, self.ROUTE_SETTLE_TIME,
                      self.MOVE_TIMEOUT_SCALE, self.MIN_MOVE_TIMEOUT, self.MOVE_TIMEOUT,
                      self.CANCEL_TIMEOUT,
                      self.MAX_MOVE_RETRIES, self.MAX_SCORE_CORRECTIONS, self.SCORE_RETRY_SLACK,
                      self.SCORE_RETRY_MARGIN_FACTOR,
                      self.CHECKPOINT_EVENT_RESERVE, self.FINISH_RESERVE)

        pending = list(checkpoints)
        attempted = []
        evaluated = set()
        failed = []
        self._active_refiner = self._start_async_route_refiner(checkpoints, self._goalpoint_id)
        try:
            if not self._execute_mission_legs(pending, attempted, evaluated, failed):
                return False
        finally:
            self._active_refiner = self._stop_async_route_refiner(self._active_refiner)

        rospy.loginfo('Checkpoint attempts complete: attempted=%d evaluated=%d failed=%s',
                      len(attempted), len(evaluated), failed)

        if rospy.is_shutdown():
            return False
        with self._state_lock:
            if self._stop_requested:
                return False
        return self._notify_mission_finished()

    def _execute_mission_legs(self, pending, attempted, evaluated, failed):
        while pending and not rospy.is_shutdown():
            with self._state_lock:
                if self._stop_requested:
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
                    curr_ori = curr_ori or [0.0, 0.0, 0.0, 1.0]
                    avail = (self._remaining_time() - 3.0 -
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
                        self._active_refiner = self._stop_async_route_refiner(self._active_refiner)
                        remaining_after = []
                        checkpoint_id = checkpoint['checkpoint_id']

            is_goal_last = (not remaining_after and self._goalpoint_id is not None and
                            checkpoint_id == self._goalpoint_id)
            move_timeout = self._move_timeout_for_pose(
                checkpoint['position'], self._checkpoint_route_orientation(checkpoint),
                is_goal=is_goal_last)
            if move_timeout <= 0.0:
                rospy.logerr('No movement budget remains for checkpoint %d', checkpoint_id)
                failed.extend(item['checkpoint_id'] for item in pending
                              if item['checkpoint_id'] not in failed)
                break

            attempted.append(checkpoint_id)
            pending.pop(0)
            leg_started_at = self._now_sec()
            movement_ok = self._move_to_checkpoint(checkpoint, move_timeout, is_goal=is_goal_last)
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
                                           current_orientation or [0.0, 0.0, 0.0, 1.0],
                                           checkpoint)
                            if current_position is not None else self.MIN_MOVE_TIMEOUT
                        )
                        retry_budget = self._remaining_time() - retry_reserve
                        retry_timeout = min(
                            self.MOVE_TIMEOUT, retry_budget,
                            max(self.MIN_MOVE_TIMEOUT, retry_estimate * self.MOVE_TIMEOUT_SCALE),
                        )
                        retry_started = self._now_sec()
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
                    self._active_refiner = self._stop_async_route_refiner(self._active_refiner)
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

            # The simulator evaluates position, camera centering, and attitude here.
            if checkpoint_id not in evaluated:
                evaluated.add(checkpoint_id)
                with self._state_lock:
                    self._passing_goal = is_goal_last
                try:
                    passed_ok = self._notify_checkpoint_passed(checkpoint_id)
                finally:
                    with self._state_lock:
                        self._passing_goal = False
                if not passed_ok:
                    rospy.logerr('Could not submit checkpoint %d result; continuing route', checkpoint_id)
                    failed.append(checkpoint_id)
                    with self._state_lock:
                        checkpoint_safe = self._checkpoint_safe
                    if not checkpoint_safe:
                        failed.extend(item['checkpoint_id'] for item in pending
                                      if item['checkpoint_id'] not in failed)
                        break

            if self._active_refiner is not None:
                pending = self._consume_async_route_refiner(
                    self._active_refiner, pending, self._goalpoint_id)
                self._active_refiner = None
        return True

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
            rospy.logerr('Mission stopped: %s', exc)

    def _stop_processing(self, request):
        try:
            with self._state_lock:
                action_active = self._action_active
                self._stop_requested = True
                refine_cancel = self._refine_cancel
            if refine_cancel is not None:
                refine_cancel.set()
            self._publish_zero_wrench()
            if action_active:
                self._command_client.cancel_goal()
            if self._checkpoint_client.get_state() in (0, 1, 6, 7):
                self._checkpoint_client.cancel_goal()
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
