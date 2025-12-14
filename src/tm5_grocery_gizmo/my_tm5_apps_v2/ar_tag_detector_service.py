#!/usr/bin/env python3
"""
AR Tag Detector Service Node for RealSense
Controllable AR tag detection with start & stop service
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped
from std_srvs.srv import SetBool
from cv_bridge import CvBridge
from tf2_ros import TransformBroadcaster
import cv2
import numpy as np


class ARTagDetectorService(Node):
    def __init__(self):
        super().__init__('ar_tag_detector_service')
        
        # Detection state
        self.detection_enabled = False
        
        # Declare parameters - 4x4, 50mm tags
        self.declare_parameter('marker_size', 0.05)
        self.declare_parameter('aruco_dict', 'DICT_4X4_50')
        self.declare_parameter('camera_frame_id', 'camera_color_optical_frame')
        self.declare_parameter('realsense_rgb_topic', '/camera/realsense2_camera_node/color/image_raw')
        self.declare_parameter('realsense_camera_info_topic', '/camera/realsense2_camera_node/color/camera_info')
        
        # Get parameters
        self.marker_size = self.get_parameter('marker_size').get_parameter_value().double_value
        aruco_dict_name = self.get_parameter('aruco_dict').get_parameter_value().string_value
        self.camera_frame_id = self.get_parameter('camera_frame_id').get_parameter_value().string_value
        rgb_topic = self.get_parameter('realsense_rgb_topic').get_parameter_value().string_value
        camera_info_topic = self.get_parameter('realsense_camera_info_topic').get_parameter_value().string_value
        
        # Initialize ArUco detector with tuned parameters for better detection
        self.aruco_dict = self.get_aruco_dict(aruco_dict_name)
        self.aruco_params = self._create_tuned_detector_params()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        
        # Logs for debugging purposes
        self.get_logger().info('AR Tag Detector Service Node')
        self.get_logger().info(f'ArUco dictionary: {aruco_dict_name}')
        self.get_logger().info(f'Marker size: {self.marker_size*1000:.1f}mm')
        self.get_logger().info(f'Camera frame: {self.camera_frame_id}')
        self.get_logger().info(f'RGB topic: {rgb_topic}')
        
        # Initialization
        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)
        self.camera_matrix = None
        self.dist_coeffs = None
        
        # Service for start/stop control
        self.control_service = self.create_service(
            SetBool,
            'ar_tag_detection_enable',
            self.enable_detection_callback
        )
        
        # Subscribe to RealSense topics
        self.image_sub = self.create_subscription(
            Image,
            rgb_topic,
            self.image_callback,
            1
        )
        
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            camera_info_topic,
            self.camera_info_callback,
            1
        )
        
        # Create publishers
        self.debug_image_pub = self.create_publisher(Image, 'ar_tag_debug_image', 10)
        
        # Import MarkerArray for visualization
        from visualization_msgs.msg import Marker, MarkerArray
        self.marker_pub = self.create_publisher(MarkerArray, 'ar_tag_markers', 10)
        
        # Detection statistics
        self.last_detection_count = 0
        self.last_detected_ids = []
        
        self.get_logger().info('AR Tag Detector ready (detection DISABLED)')
        self.get_logger().info('  Call service: ros2 service call /ar_tag_detection_enable std_srvs/srv/SetBool "{data: true}"')
        
    
    def enable_detection_callback(self, request, response):
        """Service callback to enable & disable detection"""
        self.detection_enabled = request.data
        
        if self.detection_enabled:
            self.get_logger().info('AR Tag Detection ENABLED')
            response.success = True
            response.message = 'AR tag detection enabled'
        else:
            self.get_logger().info('AR Tag Detection DISABLED')
            response.success = True
            response.message = 'AR tag detection disabled'
        
        return response
    
    def _create_tuned_detector_params(self):
        """
        Create ArUco detector parameters tuned for reliable detection.
        Establish balance between detection rate and false positive rejection.
        """
        params = cv2.aruco.DetectorParameters()
        
        # Adaptive Thresholding
        params.adaptiveThreshWinSizeMin = 5      
        params.adaptiveThreshWinSizeMax = 21     
        params.adaptiveThreshWinSizeStep = 4    
        params.adaptiveThreshConstant = 7        
        
        # Contour Filtering (reducing false positives)
        params.minMarkerPerimeterRate = 0.03     
        params.maxMarkerPerimeterRate = 4.0      
        params.polygonalApproxAccuracyRate = 0.03  
        params.minCornerDistanceRate = 0.05      
        params.minDistanceToBorder = 3           
        
        # Corner refinement (increasing pose accuracy)
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 5       
        params.cornerRefinementMaxIterations = 30  
        params.cornerRefinementMinAccuracy = 0.1  
        
        # Bit extraction 
        params.markerBorderBits = 1              
        params.minOtsuStdDev = 5.0               
        params.perspectiveRemovePixelPerCell = 4  # Default
        params.perspectiveRemoveIgnoredMarginPerCell = 0.13
        
        # Error correction (reducing false positives)
        params.maxErroneousBitsInBorderRate = 0.35 
        params.errorCorrectionRate = 0.6            

        return params
    
    def get_aruco_dict(self, dict_name):
        """Get ArUco dictionary from corresponding name"""
        aruco_dicts = {
            'DICT_4X4_50': cv2.aruco.DICT_4X4_50,
            'DICT_4X4_100': cv2.aruco.DICT_4X4_100,
            'DICT_5X5_50': cv2.aruco.DICT_5X5_50,
            'DICT_6X6_50': cv2.aruco.DICT_6X6_50,
        }
        
        if dict_name not in aruco_dicts:
            self.get_logger().warn(f'Unknown ArUco dictionary: {dict_name}, using DICT_4X4_50')
            return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        
        return cv2.aruco.getPredefinedDictionary(aruco_dicts[dict_name])
    
    def camera_info_callback(self, msg):
        """Extract camera calibration from CameraInfo message"""
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.get_logger().info(f'Camera calibration received ({msg.width}x{msg.height})')
    
    def image_callback(self, msg):
        """Process incoming image and detect AR tags present"""
        # Skip if detection is disabled
        if not self.detection_enabled:
            return
        
        if self.camera_matrix is None:
            self.get_logger().warn('Waiting for camera calibration...', throttle_duration_sec=2.0)
            return
        
        # Convert ROS Image to OpenCV
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Failed to convert image: {e}')
            return
        
        # Convert to grayscale for detection
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        
        # Image preprocessing for better detection in varied lighting
        # Utilizes CLAHE (Contrast Limited Adaptive Histogram Equalization)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        enhanced = clahe.apply(gray)
        
        # Detect markers on enhanced image
        corners, ids, rejected = self.detector.detectMarkers(enhanced)
        
        # Create debug image
        debug_image = cv_image.copy()
    
        status_text = "AR Detection: ACTIVE"
        cv2.putText(debug_image, status_text, (10, 30),
                   cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
        
        if ids is not None and len(ids) > 0:
            # Draw detected markers
            cv2.aruco.drawDetectedMarkers(debug_image, corners, ids)
            
            # Create marker array for RViz visualization
            from visualization_msgs.msg import Marker, MarkerArray
            marker_array = MarkerArray()
            
            # Process each detected marker
            for i, marker_id in enumerate(ids.flatten()):
                # Filter out invalid marker IDs 
                if marker_id > 11:
                    continue
                # Estimate pose
                obj_points = np.array([
                    [-self.marker_size/2, self.marker_size/2, 0],
                    [self.marker_size/2, self.marker_size/2, 0],
                    [self.marker_size/2, -self.marker_size/2, 0],
                    [-self.marker_size/2, -self.marker_size/2, 0]
                ], dtype=np.float32)
                
                img_points = corners[i][0]
                
                success, rvec, tvec = cv2.solvePnP(
                    obj_points,
                    img_points,
                    self.camera_matrix,
                    self.dist_coeffs,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE
                )
                
                if not success:
                    continue
                
                # Filter out detections that are too far (likely false positives)
                distance = float(np.linalg.norm(tvec))
                if distance > 1.5:  
                    continue
                if distance < 0.05:  
                    continue
                
                cv2.drawFrameAxes(
                    debug_image,
                    self.camera_matrix,
                    self.dist_coeffs,
                    rvec,
                    tvec,
                    self.marker_size * 0.5
                )
                
                # Broadcast TF
                self.broadcast_tf(marker_id, rvec, tvec, msg.header.stamp)
                
                # Create visualization marker (green square)
                vis_marker = self.create_visualization_marker(
                    marker_id,
                    tvec.flatten(),
                    rvec,
                    msg.header.stamp
                )
                marker_array.markers.append(vis_marker)
                
                # Add text with distance
                corner = corners[i][0]
                distance = float(np.linalg.norm(tvec))
                cv2.putText(
                    debug_image,
                    f'ID: {marker_id} ({distance*1000:.0f}mm)',
                    (int(corner[0][0]), int(corner[0][1]) - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2
                )
            
            # Publish marker array for RViz
            self.marker_pub.publish(marker_array)
            
            # Update detection statistics
            detected_ids = ids.flatten().tolist()
            if detected_ids != self.last_detected_ids:
                self.get_logger().info(f'Detected markers: {detected_ids}')
                self.last_detected_ids = detected_ids
        else:
            # No markers detected
            if self.last_detected_ids:
                self.get_logger().info('No markers detected')
                self.last_detected_ids = []
        
        # Publish debug image
        try:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_image_pub.publish(debug_msg)
        except Exception as e:
            self.get_logger().error(f'Failed to publish debug image: {e}')
    
    def broadcast_tf(self, marker_id, rvec, tvec, timestamp):
        """Broadcast TF transform for detected marker"""
        t = TransformStamped()
        t.header.stamp = timestamp
        t.header.frame_id = self.camera_frame_id
        t.child_frame_id = f'ar_marker_{marker_id}'
        
        # Translation
        tvec_flat = tvec.flatten()
        t.transform.translation.x = float(tvec_flat[0])
        t.transform.translation.y = float(tvec_flat[1])
        t.transform.translation.z = float(tvec_flat[2])
        
        # Rotation (convert from Rodrigues to quaternion)
        rotation_matrix, _ = cv2.Rodrigues(rvec)
        quaternion = self.rotation_matrix_to_quaternion(rotation_matrix)
        
        t.transform.rotation.x = quaternion[0]
        t.transform.rotation.y = quaternion[1]
        t.transform.rotation.z = quaternion[2]
        t.transform.rotation.w = quaternion[3]
        
        self.tf_broadcaster.sendTransform(t)
    
    def rotation_matrix_to_quaternion(self, R):
        """Convert rotation matrix to quaternion"""
        trace = np.trace(R)
        
        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            w = 0.25 / s
            x = (R[2, 1] - R[1, 2]) * s
            y = (R[0, 2] - R[2, 0]) * s
            z = (R[1, 0] - R[0, 1]) * s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s
        
        return [x, y, z, w]
    
    def create_visualization_marker(self, marker_id, position, rvec, timestamp):
        """Create a visualization marker for RViz (green square)"""
        from visualization_msgs.msg import Marker
        
        marker = Marker()
        marker.header.frame_id = self.camera_frame_id
        marker.header.stamp = timestamp
        marker.ns = 'ar_markers'
        marker.id = int(marker_id)
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        
        # Position
        marker.pose.position.x = float(position[0])
        marker.pose.position.y = float(position[1])
        marker.pose.position.z = float(position[2])
        
        # Orientation from rotation vector
        rotation_matrix, _ = cv2.Rodrigues(rvec)
        quaternion = self.rotation_matrix_to_quaternion(rotation_matrix)
        marker.pose.orientation.x = quaternion[0]
        marker.pose.orientation.y = quaternion[1]
        marker.pose.orientation.z = quaternion[2]
        marker.pose.orientation.w = quaternion[3]
        
        # Scale (marker size as a thin square)
        marker.scale.x = self.marker_size
        marker.scale.y = self.marker_size
        marker.scale.z = 0.001  # Thin square (1mm thickness)
        
        # Color (green with some transparency)
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.7
        
        # Lifetime (markers disappear after 0.5 seconds if not updated)
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 500000000  
        
        return marker


def main(args=None):
    rclpy.init(args=args)
    node = ARTagDetectorService()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

