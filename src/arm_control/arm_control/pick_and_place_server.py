import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient, CancelResponse

from arm_interfaces.action import PickAndPlace
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState

from .kinematics import ArmKinematics


class PickAndPlaceServer(Node):

    JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']
    POSITION_TOLERANCE_MM = 20

    def __init__(self):
        super().__init__('pick_and_place_server')

        self.current_joint_positions = {}

        self._active_controller_goal_handle = None
        self._cancel_requested = False
        self._controller_cancel_sent = False

        self._joint_state_subscriber = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self._trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )

        self.get_logger().info(
            'Waiting for trajectory controller...'
        )

        self._trajectory_client.wait_for_server()

        self.get_logger().info(
            'Trajectory controller connected.'
        )

        self._action_server = ActionServer(
            self,
            PickAndPlace,
            '/pick_and_place',
            self.execute_callback,
            cancel_callback=self.cancel_callback
        )

        self.get_logger().info(
            'Pick and Place Action Server is ready.'
        )

    # --------------------------------------------------
    # CANCEL HANDLING
    # --------------------------------------------------

    def cancel_callback(self, goal_handle):

        self.get_logger().warning(
            'Cancel request received for Pick and Place.'
        )

        self._cancel_requested = True

        self.cancel_controller_trajectory()

        return CancelResponse.ACCEPT

    def cancel_controller_trajectory(self):

        controller_handle = self._active_controller_goal_handle

        if controller_handle is None:
            return

        if self._controller_cancel_sent:
            return

        self._controller_cancel_sent = True

        self.get_logger().warning(
            'Sending cancellation request to trajectory controller.'
        )

        cancel_future = controller_handle.cancel_goal_async()

        cancel_future.add_done_callback(
            self.controller_cancel_response
        )

    def controller_cancel_response(self, future):

        try:
            response = future.result()

            if response.goals_canceling:
                self.get_logger().warning(
                    'Controller accepted trajectory cancellation.'
                )
            else:
                self.get_logger().error(
                    'Controller did not accept trajectory cancellation.'
                )

        except Exception as error:
            self.get_logger().error(
                f'Controller cancellation error: {error}'
            )

    # --------------------------------------------------
    # JOINT STATES
    # --------------------------------------------------

    def joint_state_callback(self, msg):

        for name, position in zip(msg.name, msg.position):
            self.current_joint_positions[name] = position

    def get_current_joints(self):

        if not all(
            name in self.current_joint_positions
            for name in self.JOINT_NAMES
        ):
            return None

        return [
            self.current_joint_positions[name]
            for name in self.JOINT_NAMES
        ]

    # --------------------------------------------------
    # FORWARD KINEMATICS AND DISTANCE
    # --------------------------------------------------

    def calculate_distance(self, target_pose):

        current_q = self.get_current_joints()

        if current_q is None:
            return -1

        fk = ArmKinematics.forward_kinematics(current_q)

        current_position = fk['position']

        dx = target_pose.position.x - current_position[0]
        dy = target_pose.position.y - current_position[1]
        dz = target_pose.position.z - current_position[2]

        distance = math.sqrt(
            dx**2 + dy**2 + dz**2
        )

        return int(round(distance * 1000))

    # --------------------------------------------------
    # ACTION FEEDBACK
    # --------------------------------------------------

    def publish_feedback(self, goal_handle, status, target_pose):

        feedback = PickAndPlace.Feedback()

        feedback.status = status
        feedback.distance = self.calculate_distance(target_pose)

        goal_handle.publish_feedback(feedback)

    # --------------------------------------------------
    # ARM MOVEMENT
    # --------------------------------------------------

    async def move_arm(
        self,
        joint_positions,
        target_pose,
        goal_handle,
        status,
        duration=3.0
    ):

        if goal_handle.is_cancel_requested:
            return False

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = self.JOINT_NAMES

        point = JointTrajectoryPoint()
        point.positions = list(joint_positions)

        point.time_from_start.sec = int(duration)

        point.time_from_start.nanosec = int(
            (duration - int(duration)) * 1e9
        )

        goal.trajectory.points = [point]

        self.get_logger().info(
            'Sending joint target (degrees): '
            f'{[round(math.degrees(q), 2) for q in joint_positions]}'
        )

        feedback_timer = self.create_timer(
            0.1,
            lambda: self.publish_feedback(
                goal_handle,
                status,
                target_pose
            )
        )

        try:
            send_future = self._trajectory_client.send_goal_async(goal)

            controller_goal_handle = await send_future

            if not controller_goal_handle.accepted:
                self.get_logger().error(
                    'Trajectory goal rejected.'
                )
                return False

            self._active_controller_goal_handle = controller_goal_handle
            self._controller_cancel_sent = False

            # Handle cancellation received before controller goal acceptance.
            if goal_handle.is_cancel_requested or self._cancel_requested:
                self.cancel_controller_trajectory()

            result_future = controller_goal_handle.get_result_async()

            result = await result_future

            if goal_handle.is_cancel_requested or self._cancel_requested:
                self.get_logger().warning(
                    'Arm movement interrupted by cancellation.'
                )
                return False

            if result.result.error_code != (
                FollowJointTrajectory.Result.SUCCESSFUL
            ):
                self.get_logger().error(
                    f'Trajectory failed: '
                    f'{result.result.error_string}'
                )
                return False

        finally:
            self._active_controller_goal_handle = None
            self._controller_cancel_sent = False

            feedback_timer.cancel()
            self.destroy_timer(feedback_timer)

        if goal_handle.is_cancel_requested or self._cancel_requested:
            return False

        distance = self.calculate_distance(target_pose)

        self.get_logger().info(
            f'Final distance from target: {distance} mm'
        )

        if distance < 0:
            self.get_logger().error(
                'Joint states unavailable for FK verification.'
            )
            return False

        if distance > self.POSITION_TOLERANCE_MM:
            self.get_logger().error(
                f'Target not reached. Error: {distance} mm'
            )
            return False

        self.get_logger().info(
            'Arm movement completed successfully.'
        )

        self.publish_feedback(goal_handle, status, target_pose)

        return True

    # --------------------------------------------------
    # GRIPPER
    # --------------------------------------------------

    def set_gripper(self, close):

        command = 'CLOSE' if close else 'OPEN'

        self.get_logger().info(
            f'Gripper {command} command '
            '(software placeholder - no physical actuator).'
        )

        return True

    # --------------------------------------------------
    # PICK AND PLACE STATE MACHINE
    # --------------------------------------------------

    async def execute_callback(self, goal_handle):

        self._cancel_requested = False
        self._active_controller_goal_handle = None
        self._controller_cancel_sent = False

        self.get_logger().info(
            'Received Pick and Place goal.'
        )

        result = PickAndPlace.Result()
        result.success = False

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return result

        current_q = self.get_current_joints()

        if current_q is None:
            self.get_logger().error(
                'Joint states are not available.'
            )
            goal_handle.abort()
            return result

        # STEP 1: PICK IK

        pick_pose = goal_handle.request.pick_pose

        pick_joints = ArmKinematics.pose_to_joint_positions(
            pick_pose,
            current_q
        )

        if pick_joints is None:
            self.get_logger().error(
                'Pick pose is unreachable or orientation is unsupported.'
            )
            goal_handle.abort()
            return result

        # STEP 2: DROP IK

        drop_pose = goal_handle.request.drop_pose

        drop_joints = ArmKinematics.pose_to_joint_positions(
            drop_pose,
            pick_joints
        )

        if drop_joints is None:
            self.get_logger().error(
                'Drop pose is unreachable or orientation is unsupported.'
            )
            goal_handle.abort()
            return result

        self.get_logger().info(
            'Both Pick and Drop poses passed IK.'
        )

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return result

        # STATUS 0: MOVING TO PICK

        self.publish_feedback(goal_handle, 0, pick_pose)

        success = await self.move_arm(
            pick_joints,
            pick_pose,
            goal_handle,
            status=0
        )

        if not success:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            return result

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return result

        # STATUS 1: GRIPPING

        self.publish_feedback(goal_handle, 1, pick_pose)

        if not self.set_gripper(close=True):
            goal_handle.abort()
            return result

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return result

        # STATUS 2: MOVING TO DROP

        self.publish_feedback(goal_handle, 2, drop_pose)

        success = await self.move_arm(
            drop_joints,
            drop_pose,
            goal_handle,
            status=2
        )

        if not success:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            return result

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return result

        # STATUS 3: DROPPING

        self.publish_feedback(goal_handle, 3, drop_pose)

        if not self.set_gripper(close=False):
            goal_handle.abort()
            return result

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return result

        # SUCCESS

        result.success = True

        goal_handle.succeed()

        self.get_logger().info(
            'Pick and Place completed successfully.'
        )

        return result


def main(args=None):

    rclpy.init(args=args)

    node = PickAndPlaceServer()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
