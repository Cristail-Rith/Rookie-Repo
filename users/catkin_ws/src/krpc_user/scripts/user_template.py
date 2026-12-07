
import json
import math
import rospy
import actionlib
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType, Navigation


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

        # Subscribers
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE THIS LINE
        self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)

        # Service server
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)  # DO NOT REMOVE THIS LINE

        self.__started = False
        self.__action_active = False
        self.__current_position = None
        rospy.set_param('/ib2_user/ready', True)  # DO NOT REMOVE THIS LINE

    def __callback_nav(self, data):
        pos = data.pose.pose.position
        self.__current_position = [float(pos.x), float(pos.y), float(pos.z)]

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
        while not rospy.is_shutdown():
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                result = self.__checkpoint_client.get_result()
                rospy.loginfo('checkpoint_passed result: %s', result)
                return result.success
        if rospy.is_shutdown():
            self.__checkpoint_client.cancel_goal()
            rospy.logwarn('checkpoint_passed action cancelled by node shutdown')
        return False

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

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

        return {
            'checkpoint_id': checkpoint_id,
            'position': [float(position[0]), float(position[1]), float(position[2])],
            'quaternion': [float(quaternion[0]), float(quaternion[1]), float(quaternion[2]), float(quaternion[3])],
        }

    def __get_fallback_12_checkpoints(self):
        """Fallback 12 checkpoints if the service fails or returns an empty payload during demo testing."""
        fallback = []
        for i in range(1, 13):
            fallback.append({
                'checkpoint_id': i,
                'position': [0.1 * i, 0.0, 0.0],
                'quaternion': [0.0, 0.0, 0.0, 1.0],
            })
        return fallback

    def __euclidean_distance(self, pos_a, pos_b):
        return math.sqrt(
            (pos_a[0] - pos_b[0]) ** 2 +
            (pos_a[1] - pos_b[1]) ** 2 +
            (pos_a[2] - pos_b[2]) ** 2
        )

    def __solve_exact_tsp(self, targets, start_pos):
        """
        Solves the exact open-ended TSP from start_pos across all targets
        using the Held-Karp dynamic programming algorithm in O(N^2 * 2^N) time.
        """
        n = len(targets)
        if n <= 1:
            return list(targets)

        start_dists = [self.__euclidean_distance(start_pos, t['position']) for t in targets]
        pairwise = [
            [self.__euclidean_distance(targets[i]['position'], targets[j]['position']) for j in range(n)]
            for i in range(n)
        ]

        num_masks = 1 << n
        inf = float('inf')
        dp = [[inf] * n for _ in range(num_masks)]
        parent = [[-1] * n for _ in range(num_masks)]

        for i in range(n):
            dp[1 << i][i] = start_dists[i]

        for mask in range(1, num_masks):
            for last in range(n):
                if not (mask & (1 << last)):
                    continue
                curr_cost = dp[mask][last]
                if curr_cost == inf:
                    continue
                dist_row = pairwise[last]
                for nxt in range(n):
                    if mask & (1 << nxt):
                        continue
                    next_mask = mask | (1 << nxt)
                    new_cost = curr_cost + dist_row[nxt]
                    if new_cost < dp[next_mask][nxt]:
                        dp[next_mask][nxt] = new_cost
                        parent[next_mask][nxt] = last

        full_mask = num_masks - 1
        best_last = min(range(n), key=lambda i: dp[full_mask][i])
        best_distance = dp[full_mask][best_last]

        ordered_indices = []
        mask = full_mask
        curr = best_last
        while curr != -1:
            ordered_indices.append(curr)
            prev = parent[mask][curr]
            mask ^= (1 << curr)
            curr = prev
        ordered_indices.reverse()

        rospy.loginfo('Exact TSP total path length: %.3f m', best_distance)
        return [targets[i] for i in ordered_indices]

    def __resolve_all_checkpoint_targets(self):
        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        rospy.loginfo('get_checkpoints result: success=%s message=%s', res.success, res.message)

        targets = []
        if not res.success:
            rospy.logwarn('get_checkpoints service failed; using 12 fallback checkpoints')
            targets = self.__get_fallback_12_checkpoints()
        else:
            try:
                payload = json.loads(res.message)
                if isinstance(payload, list):
                    raw_checkpoints = payload
                else:
                    raw_checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))

                for cp in raw_checkpoints:
                    if not isinstance(cp, dict):
                        continue
                    parsed = self.__parse_checkpoint_target(cp)
                    if parsed is not None:
                        targets.append(parsed)

                if not targets:
                    rospy.logwarn('No valid checkpoints found in payload; using 12 fallback checkpoints')
                    targets = self.__get_fallback_12_checkpoints()
            except Exception as e:
                rospy.logwarn('Failed to parse checkpoints payload: %s; using 12 fallback checkpoints', e)
                targets = self.__get_fallback_12_checkpoints()

        targets = targets[:12]
        start_pos = self.__current_position if self.__current_position is not None else [0.0, 0.0, 0.0]
        ordered_targets = self.__solve_exact_tsp(targets, start_pos)

        rospy.loginfo(
            'Resolved %d checkpoints in exact TSP order from start=%s: %s',
            len(ordered_targets),
            [round(c, 3) for c in start_pos],
            [t['checkpoint_id'] for t in ordered_targets]
        )
        return ordered_targets

    def __move_to_checkpoint(self, checkpoint_target, max_retries=2):
        position = checkpoint_target['position']
        quaternion = checkpoint_target['quaternion']
        checkpoint_id = checkpoint_target['checkpoint_id']

        self.__command.wait_for_server()

        for attempt in range(max_retries + 1):
            if rospy.is_shutdown():
                return False

            rospy.loginfo(
                'moving to checkpoint_id=%d (attempt %d/%d): x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
                checkpoint_id, attempt + 1, max_retries + 1,
                position[0], position[1], position[2],
                quaternion[0], quaternion[1], quaternion[2], quaternion[3]
            )

            target = PoseStamped()
            target.header.stamp = rospy.Time.now()
            target.header.frame_id = 'world'
            target.pose.position.x = position[0]
            target.pose.position.y = position[1]
            target.pose.position.z = position[2]
            target.pose.orientation.x = quaternion[0]
            target.pose.orientation.y = quaternion[1]
            target.pose.orientation.z = quaternion[2]
            target.pose.orientation.w = quaternion[3]

            command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
            goal = CtlCommandGoal(target=target, type=command_type)

            self.__action_active = True
            attempt_success = False
            try:
                self.__command.send_goal(goal)
                while not rospy.is_shutdown():
                    if self.__command.wait_for_result(rospy.Duration(0.2)):
                        result = self.__command.get_result()
                        rospy.loginfo('move command result (attempt %d/%d): %s', attempt + 1, max_retries + 1, result)
                        if result is not None and result.type == CtlCommandResult.TERMINATE_SUCCESS:
                            attempt_success = True
                        break
                if rospy.is_shutdown():
                    self.__command.cancel_goal()
                    rospy.logwarn('move command cancelled by node shutdown')
                    return False
            finally:
                self.__action_active = False

            if attempt_success:
                return True

            if attempt < max_retries:
                rospy.logwarn(
                    'Attempt %d/%d failed for checkpoint_id=%d; retrying in 0.5s...',
                    attempt + 1, max_retries + 1, checkpoint_id
                )
                rospy.sleep(0.5)

        rospy.logerr('All %d attempts failed for checkpoint_id=%d', max_retries + 1, checkpoint_id)
        return False

    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            checkpoint_targets = self.__resolve_all_checkpoint_targets()
            rospy.loginfo('Starting exact TSP demo run across %d checkpoints', len(checkpoint_targets))

            for idx, target in enumerate(checkpoint_targets, start=1):
                if rospy.is_shutdown():
                    return
                rospy.loginfo('--- Step %d/%d (Checkpoint ID: %d) ---', idx, len(checkpoint_targets), target['checkpoint_id'])

                if not self.__move_to_checkpoint(target):
                    rospy.logwarn('Failed to reach checkpoint_id=%d after retries; continuing to next checkpoint for demo', target['checkpoint_id'])
                    continue

                if not self.__notify_checkpoint_passed(target['checkpoint_id']):
                    rospy.logwarn('Failed to notify checkpoint_id=%d passed; continuing to next checkpoint', target['checkpoint_id'])

            if not rospy.is_shutdown():
                self.__notify_mission_finished()
        except Exception as exc:
            rospy.logerr('user flow failed: %s', exc)

    def __callback_start(self, msg):
        if self.__started:
            rospy.logwarn('start callback is already processed')
            return
        self.__started = True

        rospy.loginfo('start %s', msg)
        self.__run_user_flow(msg)

    def __stop_processing(self, request):
        try:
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