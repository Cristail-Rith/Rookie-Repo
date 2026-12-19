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
    FAN_MAX_THRUST = 0.06
    WRENCH_FAN_TOTAL_LIMIT = 0.0598
    WRENCH_FAN_FAR_TORQUE_LIMIT = 0.012
    WRENCH_FAN_TORQUE_LIMIT = 0.022
    WRENCH_FAN_CLOSE_TORQUE_LIMIT = 0.052
    WRENCH_FAN_ROT_BOOST_TORQUE_LIMIT = 0.050
    WRENCH_FAN_BRAKE_TORQUE_LIMIT = 0.011
    WRENCH_CONTROL_DT = 0.02
    LINEAR_MAX_SPEED = 0.64
    LINEAR_VELOCITY_GAIN = 6.00
    LINEAR_ACCEL_GAIN = 7.60
    LINEAR_BRAKE_ACCEL_GAIN = 9.80
    WRENCH_BRAKE_SAFETY = 0.875
    WRENCH_ROT_BRAKE_SAFETY = 0.85
    WRENCH_NAV_DELAY_COMP = 0.190
    WRENCH_ROT_NAV_DELAY_COMP = 0.200
    ANGULAR_MAX_SPEED = 1.40
    ANGULAR_RATE_GAIN = 3.30
    ANGULAR_TORQUE_GAIN = 5.80
    WRENCH_ROT_LAG_COMP = 0.105
    WRENCH_ROT_ALPHA_FACTOR = 0.89
    WRENCH_POS_TOL = 0.068
    WRENCH_ATT_TOL_DEG = 6.8
    WRENCH_VEL_TOL = 0.070
    WRENCH_OMEGA_TOL = 0.090
    WRENCH_FAST_VEL_TOL = 0.050
    WRENCH_HOLD_TIME = 0.10
    WRENCH_FAST_HOLD_TIME = 0.07
    WRENCH_ROT_FAR_DIST = 0.85
    WRENCH_ROT_NEAR_DIST = 0.35
    WRENCH_ROT_FAR_SCALE = 0.12
    WRENCH_VEL_EMA_ALPHA = 0.30
    WRENCH_FORCE_LPF_ACCEL = 0.55
    WRENCH_FORCE_LPF_BRAKE = 0.75
    WRENCH_FORCE_SLEW_ACCEL = 1.30
    WRENCH_FORCE_SLEW_BRAKE = 2.60
    WRENCH_TORQUE_SLEW = 0.030
    WRENCH_CLOSE_TORQUE_SLEW = 0.060
    WRENCH_START_RAMP_TIME = 0.07
    WRENCH_TERM_GAIN_DIST = 0.045
    WRENCH_TERM_ACCEL_GAIN = 2.30
    WRENCH_AVAIL_UP_ALPHA = 0.10
    WRENCH_HOVER_KI = 0.80
    WRENCH_HOVER_INT_DIST = 0.22
    WRENCH_HOVER_INT_VEL = 0.085
    WRENCH_HOVER_INT_LIMIT = 0.020
    WRENCH_SOFT_POS_TOL = 0.072
    WRENCH_SOFT_PROJ_TOL = 0.080
    WRENCH_SOFT_ANG_TOL_DEG = 7.1
    WRENCH_SOFT_CRIT_TOL_DEG = 6.9
    WRENCH_SOFT_VEL_TOL = 0.070
    WRENCH_SOFT_OMEGA_TOL = 0.092
    WRENCH_SOFT_HOLD_TIME = 0.10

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
    FINISH_RESERVE = 8.0
    CHECKPOINT_EVENT_RESERVE = 2.0
    MOVE_TIMEOUT_SCALE = 1.45
    MIN_MOVE_TIMEOUT = 13.0
    MAX_MOVE_RETRIES = 1
    MAX_SCORE_CORRECTIONS = 1
    SCORE_RETRY_SLACK = 3.0
    SCORE_RETRY_MARGIN_FACTOR = 1.25
    POSITION_LOCK_MARGIN_RATIO = 0.55
    TOP_BAND_SAFE_MARGIN_RATIO = 0.75
    NAVIGATION_STARTUP_TIMEOUT = 30.0
    EXACT_ROUTE_LIMIT = 14
    TRANS_SKIP_THRESHOLD = 0.03
    TRANS_ACCEL_EFF = 0.021
    TRANS_CRUISE_DIST = 1.4
    TRANS_CRUISE_SPEED = 0.25
    ROT_SKIP_THRESHOLD = 0.02
    ROT_ACCEL_EFF = 0.18
    ROT_CRUISE_ANGLE = 0.9
    ROT_CRUISE_SPEED = 0.45
    ROUTE_SETTLE_TIME = 1.2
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

    def _get_checkpoint_targets(self):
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
        orientation = orientation or [0.0, 0.0, 0.0, 1.0]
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

    def _plan_short_route(self, checkpoints, goalpoint_id=None, log_route=True):
        """Plan the shortest closed-loop cycle starting at current pose and ending at Goal."""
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
            start_orientation = current_orientation or [0.0, 0.0, 0.0, 1.0]
            start_costs = [self._leg_time(current_position, start_orientation, item)
                           for item in remaining]
            leg_costs = [[self._leg_time(left['position'],
                                         self._checkpoint_route_orientation(left), right)
                          for right in remaining] for left in remaining]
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
            last = min(
                range(count),
                key=lambda index: costs[(full_mask, index)] + (
                    self._leg_time(
                        remaining[index]['position'],
                        self._checkpoint_route_orientation(remaining[index]), goal)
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
            start_ori = current_orientation or [0.0, 0.0, 0.0, 1.0]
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
                if self._ctl_status == CtlStatusType.STAND_BY:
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
        if score_checkpoint is not None:
            dist_bands = score_checkpoint.get('distance_bands') or []
            if dist_bands:
                pos_tol = min(pos_tol, dist_bands[0][0] * 0.68)
                soft_pos_limit = min(soft_pos_limit, dist_bands[0][0] * 0.72)
                proj_pos_limit = min(proj_pos_limit, dist_bands[0][0] * 0.76)
                soft_proj_limit = min(soft_proj_limit, dist_bands[0][0] * 0.80)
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
                if roll_bands:
                    att_tol_deg = min(
                        att_tol_deg if cent_bands else self.WRENCH_ATT_TOL_DEG,
                        roll_bands[0][0] * 0.68,
                    )
                    soft_att_tol_deg = min(soft_att_tol_deg, roll_bands[0][0] * 0.72)
                    roll_limit = roll_bands[0][0] * 0.66
                    soft_roll_limit = min(self.WRENCH_SOFT_CRIT_TOL_DEG, roll_bands[0][0] * 0.70)

        rospy.loginfo(
            'Moving robot to checkpoint %d via simultaneous linear /ctl/wrench (timeout=%.1f s)',
            checkpoint_id, timeout)
        start_sim = self._now_sec()
        deadline = start_sim + max(0.0, timeout)
        soft_deadline = start_sim + max(2.0, timeout * 0.85)
        wall_deadline = time.monotonic() + max(120.0, timeout * 20.0)
        stable_since = None
        soft_stable_since = None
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
                if marker_pos is not None and (
                        cent_limit is not None or roll_limit is not None or
                        soft_cent_limit is not None or soft_roll_limit is not None):
                    view_axis = self._unit_vector([
                        marker_pos[axis] - pos[axis] for axis in range(3)])
                    if cent_limit is not None or soft_cent_limit is not None:
                        cam_fwd = self._unit_vector(self._rotate_vector([1.0, 0.0, 0.0], q_m))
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
                    (1.0 - self._smoothstep(0.030, 0.065, speed_ema)) *
                    (1.0 - self._smoothstep(0.025, 0.055, max(0.0, v_along)))
                )
                s_close = (1.0 - self._smoothstep(0.08, 0.22, dist)) * safe_to_boost
                base_tl = self.WRENCH_FAN_TORQUE_LIMIT + (
                    self.WRENCH_FAN_CLOSE_TORQUE_LIMIT - self.WRENCH_FAN_TORQUE_LIMIT) * s_close
                base_tl = base_tl + (self.WRENCH_FAN_FAR_TORQUE_LIMIT - base_tl) * s_far
                t_tr_e = 2.0 * math.sqrt(max(0.02, dist) / 0.030)
                t_rot_e = theta / 0.38 + 0.6
                urgency = (
                    self._smoothstep(0.75, 1.25, t_rot_e / max(0.4, t_tr_e)) *
                    self._smoothstep(15.0, 50.0, ang_deg)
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
                    (1.0 - self._smoothstep(6.0, 18.0, ang_deg))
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
                    eff_safety = self.WRENCH_BRAKE_SAFETY + (
                        self.WRENCH_ROT_BRAKE_SAFETY - self.WRENCH_BRAKE_SAFETY) * s_turning
                    eff_delay = self.WRENCH_NAV_DELAY_COMP + (
                        self.WRENCH_ROT_NAV_DELAY_COMP - self.WRENCH_NAV_DELAY_COMP) * s_turning
                    a_brake = (filt_avail * eff_safety) / self.BODY_MASS
                    d_eff = max(0.0, dist - eff_delay * max(0.0, v_along))
                    v_speed = min(
                        self.LINEAR_MAX_SPEED,
                        math.sqrt(2.0 * a_brake * d_eff),
                        self.LINEAR_VELOCITY_GAIN * d_eff,
                    )
                    if elapsed < self.WRENCH_START_RAMP_TIME:
                        ramp_s = self._smoothstep(0.0, self.WRENCH_START_RAMP_TIME, elapsed)
                        v_along_init = max(0.0, v_along)
                        v_speed = v_along_init + (v_speed - v_along_init) * ramp_s
                    v_ref = (v_speed * dir_world[0], v_speed * dir_world[1], v_speed * dir_world[2])
                else:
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

                near_brake_zone = 1.0 - self._smoothstep(0.32, 0.50, dist)
                over_v = self._smoothstep(-0.006, 0.020, v_along - v_speed)
                over_vmax = self._smoothstep(
                    self.LINEAR_MAX_SPEED - 0.015, self.LINEAR_MAX_SPEED + 0.015, speed_ema)
                s_br = max(near_brake_zone * over_v, over_vmax)
                accel_gain = self.LINEAR_ACCEL_GAIN + (
                    self.LINEAR_BRAKE_ACCEL_GAIN - self.LINEAR_ACCEL_GAIN) * s_br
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

                s_br_lpf = (1.0 - self._smoothstep(0.45, 0.70, dist)) * self._smoothstep(
                    -0.005, 0.025, v_along - v_speed)
                a_lpf = self.WRENCH_FORCE_LPF_ACCEL + (
                    self.WRENCH_FORCE_LPF_BRAKE - self.WRENCH_FORCE_LPF_ACCEL) * s_br_lpf
                f_body = [(1.0 - a_lpf) * prev_fb[i] + a_lpf * f_body[i] for i in range(3)]
                slew_rate = self.WRENCH_FORCE_SLEW_ACCEL + (
                    self.WRENCH_FORCE_SLEW_BRAKE - self.WRENCH_FORCE_SLEW_ACCEL) * s_br_lpf
                f_body = list(self._scale_force_for_fan_limit(
                    self._slew_limit_vec3(f_body, prev_fb, slew_rate * step_dt), t_body))

                proj_dx = (pos[0] + v_ema[0] * self.WRENCH_NAV_DELAY_COMP) - target_pos[0]
                proj_dy = (pos[1] + v_ema[1] * self.WRENCH_NAV_DELAY_COMP) - target_pos[1]
                proj_dz = (pos[2] + v_ema[2] * self.WRENCH_NAV_DELAY_COMP) - target_pos[2]
                dist_proj = math.sqrt(proj_dx * proj_dx + proj_dy * proj_dy + proj_dz * proj_dz)

                now = self._now_sec()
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

        # Start the five-minute budget with the simulator's mission-start event.
        self._mission_started_at = self._now_sec()
        if not self._notify_mission_start():
            raise RuntimeError('mission start was rejected')

        checkpoints = self._get_checkpoint_targets()
        rospy.loginfo('Route estimate=%.1f s wrench=%s v_max=%.2f w_max=%.2f '
                      'trans_a=%.3f rot_a=%.3f settle=%.1f s; move scale=%.2f timeout=[%.1f, %.1f] s '
                      'cancel=%.1f s; retries move=%d score=%d slack=%.1f s margin=%.2f; '
                      'event reserve=%.1f s finish reserve=%.1f s',
                      self._estimate_route_time(checkpoints), self.USE_WRENCH_CONTROL,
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
            rospy.logerr('Mission stopped: %s', exc)

    def _stop_processing(self, request):
        try:
            with self._state_lock:
                action_active = self._action_active
                self._stop_requested = True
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
