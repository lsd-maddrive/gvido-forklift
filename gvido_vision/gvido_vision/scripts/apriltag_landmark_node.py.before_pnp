#!/usr/bin/env python3
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from pupil_apriltags import Detector
from scipy.spatial.transform import Rotation
from rtabmap_msgs.msg import LandmarkDetection, LandmarkDetections


class AprilTagLandmarkNode(Node):
    def __init__(self):
        super().__init__('apriltag_landmark_node')
        self.declare_parameter('tag_size', 0.162)
        self.declare_parameter('family', 'tag36h11')
        self.declare_parameter('lin_variance', 0.0025)   # (5 см)^2
        self.declare_parameter('ang_variance', 0.05)     # ~13 град; 9999 = игнорировать ориентацию
        self.declare_parameter('min_decision_margin', 30.0)
        self.declare_parameter('max_distance', 3.0)

        self.tag_size = self.get_parameter('tag_size').value
        self.family = self.get_parameter('family').value
        self.lin_var = self.get_parameter('lin_variance').value
        self.ang_var = self.get_parameter('ang_variance').value
        self.min_margin = self.get_parameter('min_decision_margin').value
        self.max_dist = self.get_parameter('max_distance').value

        self.bridge = CvBridge()
        self.detector = Detector(families=self.family, nthreads=2, quad_decimate=1.5)
        self.camera_params = None

        self.create_subscription(CameraInfo, '/oak/oak/rgb/camera_info',
                                 self.info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/oak/oak/rgb/image_raw',
                                 self.image_cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(LandmarkDetections, '/landmark_detections', 10)

    def info_cb(self, msg):
        k = msg.k
        params = (k[0], k[4], k[2], k[5])  # fx, fy, cx, cy из реальной калибровки
        if self.camera_params != params:
            self.camera_params = params
            self.get_logger().info(f'Интринсики: fx={k[0]:.1f} fy={k[4]:.1f} '
                                   f'cx={k[2]:.1f} cy={k[5]:.1f} ({msg.width}x{msg.height})')

    def image_cb(self, msg):
        if self.camera_params is None:
            return
        gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        tags = self.detector.detect(gray, estimate_tag_pose=True,
                                    camera_params=self.camera_params,
                                    tag_size=self.tag_size)

        out = LandmarkDetections()
        out.header = msg.header  # ВАЖНО: время и фрейм картинки

        for tag in tags:
            if tag.hamming != 0 or tag.decision_margin < self.min_margin:
                continue
            if tag.tag_id <= 0:
                self.get_logger().warn(f'Тег id={tag.tag_id}: RTAB-Map требует id > 0, пропускаю')
                continue
            t = tag.pose_t.flatten()
            if t[2] <= 0.0 or np.linalg.norm(t) > self.max_dist:
                continue

            q = Rotation.from_matrix(tag.pose_R).as_quat()  # x, y, z, w

            det = LandmarkDetection()
            det.header = msg.header
            det.landmark_frame_id = f'{self.family}:{tag.tag_id}'
            det.id = int(tag.tag_id)
            det.size = float(self.tag_size)
            det.pose.pose.position.x = float(t[0])
            det.pose.pose.position.y = float(t[1])
            det.pose.pose.position.z = float(t[2])
            det.pose.pose.orientation.x = float(q[0])
            det.pose.pose.orientation.y = float(q[1])
            det.pose.pose.orientation.z = float(q[2])
            det.pose.pose.orientation.w = float(q[3])

            # дисперсия растёт с квадратом расстояния
            dist = float(np.linalg.norm(t))
            lin = self.lin_var * max(1.0, dist * dist)
            cov = [0.0] * 36
            cov[0] = cov[7] = cov[14] = lin
            cov[21] = cov[28] = cov[35] = self.ang_var
            det.pose.covariance = cov

            out.landmarks.append(det)

        if out.landmarks:
            self.pub.publish(out)


def main():
    rclpy.init()
    node = AprilTagLandmarkNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()