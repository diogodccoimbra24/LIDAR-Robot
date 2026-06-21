import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np


# Map marker ID to room name (adjust to your setup)
ROOM_NAMES = {
    1: "Assembly Line",
    2: "Office",
    3: "Machine Room",
    4: "Storage",
    5: "Corridor",
}


class ArucoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')
        self.image_sub = self.create_subscription(Image, '/camera/image_raw/image_color', self.image_callback, 10)
        self.room_pub = self.create_publisher(String, '/current_room', 10)
        self.bridge = CvBridge()

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        self.MARKER_MIN_AREA = 2000
        self.ROOM_CONFIRM_FRAMES = 5
        self.current_room = None
        self.candidate_room = None
        self.frame_counter = 0

        self.get_logger().info('ArUco detection node started')

    def image_callback(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'CvBridge error: {e}')
            return

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)

        if ids is None or len(ids) == 0:
            return

        # Pick the marker with the biggest area (closest)
        biggest_area = 0
        best_id = None
        for i, marker_id in enumerate(ids):
            c = corners[i][0]
            area = cv2.contourArea(c)
            if area > self.MARKER_MIN_AREA and area > biggest_area:
                biggest_area = area
                best_id = int(marker_id[0])

        if best_id is None:
            return

        # Confirm room change across multiple frames
        if best_id == self.candidate_room:
            self.frame_counter += 1
        else:
            self.candidate_room = best_id
            self.frame_counter = 1

        if self.frame_counter >= self.ROOM_CONFIRM_FRAMES and self.current_room != self.candidate_room:
            self.current_room = self.candidate_room
            room_name = ROOM_NAMES.get(self.current_room, f"ID {self.current_room}")
            msg = String()
            msg.data = room_name
            self.room_pub.publish(msg)
            self.get_logger().info(f'Entered: {room_name} (ID {self.current_room})')


def main(args=None):
    rclpy.init(args=args)
    node = ArucoNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
