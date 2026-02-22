#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

class ButlerNavManager(Node):
    def __init__(self):
        super().__init__('butler_nav_manager')
        
        # Subscribers
        self.create_subscription(PoseStamped, '/butler/goal_request', self.goal_callback, 10)
        self.create_subscription(String, '/butler/goal_cancel', self.cancel_callback, 10)
        
        # Publishers
        self.status_pub = self.create_publisher(String, '/butler/goal_status', 10)
        
        self.nav = BasicNavigator()
        self.current_goal_active = False
        
        self.timer = self.create_timer(0.2, self.monitor_navigation)
        self.get_logger().info('Butler Navigation Manager (Execution Layer) Started.')

    def goal_callback(self, msg):
        self.get_logger().info(f'Received new goal request: {msg.pose.position.x}, {msg.pose.position.y}')
        self.nav.goToPose(msg)
        self.current_goal_active = True

    def cancel_callback(self, msg):
        self.get_logger().info('Goal cancel requested.')
        if self.current_goal_active:
            self.nav.cancelTask()
            # Immediately publish CANCELLED to unblock the Behavior Tree without waiting for Nav2
            self.publish_status('CANCELLED')
            self.current_goal_active = False

    def monitor_navigation(self):
        if not self.current_goal_active:
            return
            
        if not self.nav.isTaskComplete():
            self.publish_status('RUNNING')
        else:
            result = self.nav.getResult()
            if result == TaskResult.SUCCEEDED:
                self.publish_status('SUCCESS')
                self.current_goal_active = False
            elif result == TaskResult.CANCELED:
                self.publish_status('CANCELLED')
                self.current_goal_active = False
            elif result == TaskResult.FAILED:
                self.publish_status('ABORTED')
                self.current_goal_active = False
            else:
                # If UNKNOWN/None, it means Nav2 Simple Commander hasn't actually established the goal yet
                self.publish_status('RUNNING')

    def publish_status(self, status):
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ButlerNavManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
