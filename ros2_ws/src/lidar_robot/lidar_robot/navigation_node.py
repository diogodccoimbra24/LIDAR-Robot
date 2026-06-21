import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math


class NavigationNode(Node):
    def __init__(self):
        super().__init__('navigation_node')
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.SAFE_DISTANCE = 0.50
        self.FORWARD_SPEED = 0.35
        self.TURN_SPEED = 1.0
        self.TURN_LINEAR = 0.15
        self.actual_state = None
        self.stuck_counter = 0
        self.STUCK_LIMIT = 80

    def scan_callback(self, msg):
        ranges = list(msg.ranges)
        n = len(ranges)
        front = min(ranges[int(n*0.458):int(n*0.544)])
        front_left = min(ranges[int(n*0.333):int(n*0.461)])
        front_right = min(ranges[int(n*0.541):int(n*0.669)])
        left = min(ranges[int(n*0.208):int(n*0.294)])
        right = min(ranges[int(n*0.708):int(n*0.794)])

        def clean(val):
            if math.isinf(val) or math.isnan(val) or val == 0.0:
                return 999.0
            return val

        front = clean(front)
        front_left = clean(front_left)
        front_right = clean(front_right)
        left = clean(left)
        right = clean(right)
        twist = Twist()

        if front > self.SAFE_DISTANCE and front_left > self.SAFE_DISTANCE and front_right > self.SAFE_DISTANCE:
            self.actual_state = None
            self.stuck_counter = 0
            twist.linear.x = self.FORWARD_SPEED
            twist.angular.z = 0.0
        else:
            if self.actual_state is None:
                self.actual_state = "left" if left > right else "right"
                self.stuck_counter = 0
            else:
                self.stuck_counter += 1

            if self.stuck_counter > self.STUCK_LIMIT:
                twist.linear.x = -self.FORWARD_SPEED
                twist.angular.z = 0.0
                if self.stuck_counter > self.STUCK_LIMIT + 30:
                    self.actual_state = None
                    self.stuck_counter = 0
            elif self.actual_state == "left":
                twist.linear.x = self.TURN_LINEAR
                twist.angular.z = self.TURN_SPEED
            else:
                twist.linear.x = self.TURN_LINEAR
                twist.angular.z = -self.TURN_SPEED

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
