import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
import math


def quaternion_from_yaw(yaw):
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class OdomPublisher(Node):
    def __init__(self):
        super().__init__('odom_publisher')
        # Force use_sim_time
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
        self.gps_sub = self.create_subscription(PointStamped, '/gps', self.gps_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom_ground_truth', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.last_position = None
        self.initial_position = None
        self.current_yaw = 0.0
        self.get_logger().info('GPS-only odometry publisher started (using sim time)')

    def gps_callback(self, msg):
        position = (msg.point.x, msg.point.y)
        if self.initial_position is None:
            self.initial_position = position
            self.last_position = position
            return

        dx = position[0] - self.last_position[0]
        dy = position[1] - self.last_position[1]
        if math.sqrt(dx*dx + dy*dy) > 0.01:
            self.current_yaw = math.atan2(dy, dx)
        self.last_position = position

        # Use the timestamp from the GPS message (sim time)
        stamp = msg.header.stamp
        x = position[0] - self.initial_position[0]
        y = position[1] - self.initial_position[1]
        q = quaternion_from_yaw(self.current_yaw)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation = q
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = OdomPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
