import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from arm_interfaces.action import PickAndPlace
from geometry_msgs.msg import Pose

import threading


class CancelTest(Node):

    def __init__(self):
        super().__init__('cancel_test')

        self.client = ActionClient(
            self,
            PickAndPlace,
            '/pick_and_place'
        )

    def run_test(self):
        self.get_logger().info('Waiting for action server...')
        self.client.wait_for_server()

        goal = PickAndPlace.Goal()

        goal.pick_pose.position.x = 0.2
        goal.pick_pose.position.y = 0.0
        goal.pick_pose.position.z = 0.2

        goal.pick_pose.orientation.y = -0.5
        goal.pick_pose.orientation.w = 0.8660254

        goal.drop_pose.position.x = 0.2
        goal.drop_pose.position.y = 0.1
        goal.drop_pose.position.z = 0.2

        goal.drop_pose.orientation.x = 0.11487646
        goal.drop_pose.orientation.y = -0.48662449
        goal.drop_pose.orientation.z = 0.19897187
        goal.drop_pose.orientation.w = 0.84285835

        self.get_logger().info('Sending goal...')

        future = self.client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )

        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected!')
            return

        self.get_logger().info('Goal accepted!')

        self.get_logger().info('Waiting 1 second before cancellation...')
        threading.Event().wait(1.0)

        self.get_logger().info('Sending cancel request...')

        cancel_future = goal_handle.cancel_goal_async()

        rclpy.spin_until_future_complete(self, cancel_future)

        self.get_logger().info(
            f'Cancel response: {cancel_future.result()}'
        )

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result()

        self.get_logger().info(
            f'Final action status: {result.status}'
        )

        self.get_logger().info(
            f'Success: {result.result.success}'
        )

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback

        self.get_logger().info(
            f'Distance: {feedback.distance} mm, '
            f'Status: {feedback.status}'
        )


def main():
    rclpy.init()

    node = CancelTest()

    try:
        node.run_test()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
