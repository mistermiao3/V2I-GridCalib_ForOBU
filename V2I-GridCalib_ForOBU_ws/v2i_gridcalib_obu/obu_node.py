# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from v2i_gridcalib_interfaces.action import RequestCalibration
import cv2
from cv_bridge import CvBridge
from ros2_numpy import numpify
import numpy as np
from scipy.spatial.transform import Rotation

from .feature_matcher import FeatureMatcher
from .particle_filter import ParticleFilter6DoF

class OBUNode(Node):
    """
    The main node for the On-Board Unit (OBU). It subscribes to the vehicle's camera,
    triggers the calibration process by calling an action server on the RSU,
    and then performs feature matching and pose estimation using a particle filter.
    车载单元（OBU）的主节点。它订阅车辆的相机，通过调用RSU上的Action服务来触商标定流程，
    然后执行特征匹配和基于粒子滤波器的位姿估计。
    """
    def __init__(self):
        super().__init__('v2i_gridcalib_obu_node')
        self.bridge = CvBridge()
        self.is_calibrating = False

        # --- Parameters ---
        self.declare_parameter('handshake_mode', 'gnss') # 'gnss' or 'vision'
        self.declare_parameter('num_particles', 100)
        
        # --- Subscribers ---
        self.camera_sub = self.create_subscription(Image, '/vehicle/front_camera/image_raw', self.camera_callback, 10)
        self.cam_info_sub = self.create_subscription(CameraInfo, '/vehicle/front_camera/camera_info', self.cam_info_callback, 10)
        self.obu_cam_info = None

        # --- Publisher ---
        self.pose_pub = self.create_publisher(PoseStamped, '/v2i_gridcalib/calibrated_pose', 10)
        
        # --- Action Client ---
        self._action_client = ActionClient(self, RequestCalibration, '/v2i_gridcalib/request_calibration')

        # --- Core Modules ---
        self.matcher = FeatureMatcher()
        self.filter = ParticleFilter6DoF(
            num_particles=self.get_parameter('num_particles').value,
            weights_params={'lambda1': 1.0, 'lambda2': 100.0, 'sigma': 50.0}
        )
        self.filter_initialized = False

    def cam_info_callback(self, msg):
        self.obu_cam_info = msg
        # We only need it once, so we can destroy the subscriber
        self.destroy_subscription(self.cam_info_sub)
        self.get_logger().info('OBU camera info received.')

    def camera_callback(self, msg):
        if self.is_calibrating or self.obu_cam_info is None:
            return
        
        self.get_logger().info('New camera image received. Triggering calibration.')
        self.is_calibrating = True
        self.current_obu_image_msg = msg # Store for processing after getting RSU data

        # 1. Send goal to RSU
        self._action_client.wait_for_server()
        goal_msg = RequestCalibration.Goal()
        goal_msg.handshake_mode = self.get_parameter('handshake_mode').value
        # In a real scenario, you would get this from a GNSS/IMU topic
        goal_msg.heading_angle = 10.0 # Dummy value for now
        
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected by RSU')
            self.is_calibrating = False
            return
        
        self.get_logger().info('Goal accepted by RSU')
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info('Received result from RSU.')

        # 2. Process the data
        # Convert ROS messages to processable formats (OpenCV/NumPy)
        obu_img_gray = self.bridge.imgmsg_to_cv2(self.current_obu_image_msg, 'mono8')
        raster_view_np = numpify(result.raster_view) # Shape (H, W, 4)
        anchor_img_gray = self.bridge.imgmsg_to_cv2(result.anchor_image, 'mono8')

        # 3. Feature Matching
        matches_2d_3d = self.matcher.match_2d_3d(obu_img_gray, raster_view_np)
        matches_2d_2d = self.matcher.match_2d_2d(obu_img_gray, anchor_img_gray)
        self.get_logger().info(f'Found {len(matches_2d_3d[0])} 2D-3D matches and {len(matches_2d_2d[0])} 2D-2D matches.')

        if len(matches_2d_3d[0]) < 20 or len(matches_2d_2d[0]) < 20:
            self.get_logger().warn('Not enough matches found. Skipping frame.')
            self.is_calibrating = False
            return
        
        # 4. Particle Filter Estimation
        if not self.filter_initialized:
            # TODO: Define more realistic priors based on intersection geometry
            priors = {'tx':(-10,10), 'ty':(-50,-10), 'tz':(1,3), 'yaw':(-10,10), 'pitch':(-5,5), 'roll':(-5,5)}
            self.filter.initialize_particles_guided(priors)
            self.filter_initialized = True

        q = result.anchor_camera_extrinsic.orientation
        t = result.anchor_camera_extrinsic.position
        R_rsu_anchor = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
        t_rsu_anchor = np.array([t.x, t.y, t.z])
        T_rsu_anchor = np.vstack([np.hstack([R_rsu_anchor, t_rsu_anchor.reshape(3,1)]), [0,0,0,1]])
        
        # Run filter for a few iterations
        for i in range(5): # 5 iterations per frame
            self.filter.update_weights(matches_2d_3d, matches_2d_2d, self.obu_cam_info, result.anchor_camera_info, T_rsu_anchor)
            self.filter.resample()

        # 5. Get and Publish Result
        mean_t, mean_q = self.filter.get_mean_pose()
        self.get_logger().info(f'Calibration Result: t={mean_t}, q={mean_q}')
        
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = "rsu_frame" # Pose of OBU camera in RSU frame
        pose_msg.pose.position.x, pose_msg.pose.position.y, pose_msg.pose.position.z = mean_t
        pose_msg.pose.orientation.x, pose_msg.pose.orientation.y, pose_msg.pose.orientation.z, pose_msg.pose.orientation.w = mean_q
        self.pose_pub.publish(pose_msg)

        # Ready for next frame
        self.is_calibrating = False

def main(args=None):
    rclpy.init(args=args)
    node = OBUNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()