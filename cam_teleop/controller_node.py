import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class TeleopNode(Node):
    def __init__(self):
        super().__init__('cam_teleop_node')
        self.declare_parameter('mode', 'click')
        self.declare_parameter('robot', 'turtlebot')
        self.declare_parameter('aruco_dict', 'DICT_4X4_50')

        self.mode = self.get_parameter('mode').value
        self.robot = self.get_parameter('robot').value

        self.sub = self.create_subscription(Image, '/image_raw', self.on_image, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ur_pub = self.create_publisher(
            JointTrajectory,
            '/scaled_joint_trajectory_controller/joint_trajectory',
            10
        )

        self.last_frame_h = 480
        self.current_pan = 0.0

        self.window_name = 'control_ui'
        cv2.namedWindow(self.window_name)
        cv2.setMouseCallback(self.window_name, self.on_mouse)

        dict_id = getattr(cv2.aruco, self.get_parameter('aruco_dict').value)
        self.use_new_aruco = hasattr(cv2.aruco, 'ArucoDetector')
        if self.use_new_aruco:
            self.aruco_detector = cv2.aruco.ArucoDetector(
                cv2.aruco.getPredefinedDictionary(dict_id),
                cv2.aruco.DetectorParameters()
            )
        else:
            self.aruco_dict = cv2.aruco.Dictionary_get(dict_id)
            self.aruco_params = cv2.aruco.DetectorParameters_create()

    def on_mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and self.mode == 'click':
            direction = 1.0 if y < self.last_frame_h / 2 else -1.0
            self.send_motion(direction)

    def on_image(self, msg: Image):
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1).copy()
        if msg.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        elif msg.encoding == 'yuv422_yuy2':
            frame = cv2.cvtColor(frame, cv2.COLOR_YUV2BGR_YUY2)

        self.last_frame_h = frame.shape[0]
        cv2.line(frame, (0, frame.shape[0] // 2), (frame.shape[1], frame.shape[0] // 2), (0, 255, 0), 1)

        if self.mode == 'aruco':
            if self.use_new_aruco:
                corners, ids, _ = self.aruco_detector.detectMarkers(frame)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(frame, self.aruco_dict, parameters=self.aruco_params)

            if ids is not None and len(corners) > 0:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                center_y = float(corners[0][0][:, 1].mean())
                direction = 1.0 if center_y < frame.shape[0] / 2 else -1.0
                self.send_motion(direction)

        cv2.imshow(self.window_name, frame)
        cv2.waitKey(1)

    def send_motion(self, direction: float):
        if self.robot == 'turtlebot':
            msg = Twist()
            msg.linear.x = 0.2 * direction
            self.cmd_pub.publish(msg)
        elif self.robot == 'ur5':
            self.current_pan += 0.15 * direction
            traj = JointTrajectory()
            traj.joint_names = [
                'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'
            ]
            pt = JointTrajectoryPoint()
            pt.positions = [self.current_pan, -1.57, 0.0, -1.57, 0.0, 0.0]
            pt.time_from_start = Duration(sec=1, nanosec=500_000_000)
            traj.points = [pt]
            self.ur_pub.publish(traj)


def main():
    rclpy.init()
    node = TeleopNode()
    try:
        rclpy.spin(node)
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()
