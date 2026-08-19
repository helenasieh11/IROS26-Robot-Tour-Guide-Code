# this code is a ROS node that detects ArUco markers in camera images and estimates the position of a head based on the detected markers. 
# It uses OpenCV for image processing and tf for broadcasting the head position in the TF tree. 
# The node subscribes to camera image and camera info topics, processes the images to detect markers, estimates their pose, and publishes the head position as a TF transform. 
# It also includes basic PID control for adjusting the head's pan and tilt angles based on marker positions.


# !/usr/bin/env python3
import numpy as np
import cv2
import cv2.aruco as aruco
import rospy
import tf
from sensor_msgs.msg import CameraInfo, Image
from cv_bridge import CvBridge
import trajectory_msgs.msg
import tf2_ros
import geometry_msgs.msg
import tf2_geometry_msgs
import time
from sensor_msgs.msg import CompressedImage # for compressed image support

class ArUcoHeadDetector:
    def __init__(self, name, image_topic, camera_info_topic, frame_id):
        self.name = name
        self.image_topic = image_topic
        self.camera_info_topic = camera_info_topic
        self.frame_id = frame_id

        self.last_marker_time = time.time()  # Timestamp of the last marker detection
        self.marker_timeout = 5  # 20 seconds timeout for marker detection

        self.current_pan = 0.0
        self.current_tilt = 0.0

        self.prev_error_x = 0  # Initialize previous error for pan
        self.prev_error_y = 0  # Initialize previous error for tilt

        self.deadzone_x = 10  # Deadzone threshold for pan (in pixels)
        self.deadzone_y = 10  # Deadzone threshold for tilt (in pixels)
        self.max_pan_speed = 0.08  # Max pan speed
        self.max_tilt_speed = 0.08  # Max tilt speed
        

        # PID proportional gains (0.0002)
        self.pan_kp = 0.0002
        self.tilt_kp = 0.0002

        # Lower gains specifically for d435i to reduce overshoot
        if self.name == "d435i":
            self.pan_kp = 0.0001
            self.tilt_kp = 0.0001

        self.enable_head_control = (self.name in ["hsrb", "d435i"])

        self.marker_size = 0.1  # approx marker size
        self.cube_to_head_offset = np.array([-0.3, 0, 0.1])

        self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_6X6_1000)

        # Board setup (simplified, no changes here)
        c_pt = self.marker_size / 2
        board_ids = np.array([[0], [1], [2], [3], [4], [5]], dtype=np.int32)
        board_corners = [
            np.array([[-c_pt, c_pt, c_pt], [c_pt, c_pt, c_pt], [c_pt, -c_pt, c_pt], [-c_pt, -c_pt, c_pt]], dtype=np.float32),
            np.array([[-c_pt, -c_pt, c_pt], [c_pt, -c_pt, c_pt], [c_pt, -c_pt, -c_pt], [-c_pt, -c_pt, -c_pt]], dtype=np.float32),
            np.array([[-c_pt, c_pt, c_pt], [-c_pt, -c_pt, c_pt], [-c_pt, -c_pt, -c_pt], [-c_pt, c_pt, -c_pt]], dtype=np.float32),
            np.array([[c_pt, c_pt, c_pt], [-c_pt, c_pt, c_pt], [-c_pt, c_pt, -c_pt], [c_pt, c_pt, -c_pt]], dtype=np.float32),
            np.array([[c_pt, -c_pt, c_pt], [c_pt, c_pt, c_pt], [c_pt, c_pt, -c_pt], [c_pt, -c_pt, -c_pt]], dtype=np.float32),
            np.array([[-c_pt, -c_pt, -c_pt], [c_pt, -c_pt, -c_pt], [c_pt, c_pt, -c_pt], [-c_pt, c_pt, -c_pt]], dtype=np.float32)
        ]
        self.board = aruco.Board(board_corners, self.aruco_dict, board_ids)

        self.camera_matrix = None
        self.dist_coeffs = None
        self.bridge = CvBridge()
        self.tf_broadcaster = tf.TransformBroadcaster()

        # self.image_sub = rospy.Subscriber(self.image_topic, Image, self.image_callback, queue_size=1)
        self.image_sub = rospy.Subscriber(self.image_topic, CompressedImage, self.image_callback, queue_size=1)

        self.camera_info_sub = rospy.Subscriber(self.camera_info_topic, CameraInfo, self.camera_info_callback)

        self.head_pub = rospy.Publisher(
            '/hsrb/head_trajectory_controller/command',
            trajectory_msgs.msg.JointTrajectory, queue_size=10)

        # Joint limits and start position
        self.pan_min, self.pan_max = -1.5, 1.5
        self.tilt_min, self.tilt_max = -0.6, 0.6
        self.current_pan, self.current_tilt = 0.0, 0.0 # was 0.0 

        self.img_center_x = None
        self.img_center_y = None

    def camera_info_callback(self, msg):
        self.camera_matrix = np.array(msg.K).reshape((3, 3))
        self.dist_coeffs = np.array(msg.D)
        self.img_center_x = msg.width / 2
        self.img_center_y = msg.height / 2

    def update_pid(self, error_x, error_y):
        """Update pan and tilt angles using proportional control."""
        pan_delta = self.pan_kp * error_x
        tilt_delta = self.tilt_kp * error_y

        self.current_pan = np.clip(self.current_pan + pan_delta, self.pan_min, self.pan_max)
        self.current_tilt = np.clip(self.current_tilt + tilt_delta, self.tilt_min, self.tilt_max)

    def publish_head_position(self):
        traj = trajectory_msgs.msg.JointTrajectory()
        traj.header.stamp = rospy.Time.now() 
        traj.joint_names = ["head_pan_joint", "head_tilt_joint"]

        point = trajectory_msgs.msg.JointTrajectoryPoint()
        point.positions = [self.current_pan, self.current_tilt]
        point.velocities = [0.2, 0.2]
        point.time_from_start = rospy.Duration(0.3)  

        traj.points.append(point)

        rospy.loginfo(f"[{self.name}] Publishing pan: {self.current_pan:.3f}, tilt: {self.current_tilt:.3f}")
        self.head_pub.publish(traj)


    def image_callback(self, msg):
        # Check if camera matrix and distortion coefficients are available
        if self.camera_matrix is None or self.dist_coeffs is None or self.img_center_x is None:
            return

        try:
            # Convert the compressed image message to a cv2 image
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logwarn(f"[{self.name}] Image conversion failed: {e}")
            return

        # Convert the image to grayscale for ArUco marker detection
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        
        # Detect ArUco markers
        corners, ids, _ = aruco.detectMarkers(gray, self.aruco_dict)

        if ids is None or len(ids) == 0:
            # If no markers detected, check if the timeout is reached and move the head to default position (0, 0)
            if time.time() - self.last_marker_time > self.marker_timeout:
                rospy.loginfo(f"[{self.name}] No markers detected for {self.marker_timeout} seconds. Moving head to (0, 0).")
                self.current_pan = 0.0
                self.current_tilt = 0.0
                self.publish_head_position()
                rospy.loginfo(f"[{self.name}] Head set to (0, 0).")
            return

        # Update the time when the last marker was detected
        self.last_marker_time = time.time()

        # Estimate the pose of the board (ArUco markers)
        retval, rvec, tvec = aruco.estimatePoseBoard(
            corners, ids, self.board, self.camera_matrix, self.dist_coeffs, None, None
        )

        if retval <= 0:
            rospy.loginfo(f"[{self.name}] Pose estimation failed.")
            return

        # Calculate the rotation matrix (R) and convert it to a quaternion
        R, _ = cv2.Rodrigues(rvec)
        T = np.eye(4)
        T[:3, :3] = R
        quaternion = tf.transformations.quaternion_from_matrix(T)

        # Calculate head position from the pose transformation
        head_pos = R.dot(self.cube_to_head_offset) + tvec.flatten()

        # Send the transform to tf2
        self.tf_broadcaster.sendTransform(
            head_pos,
            quaternion,
            rospy.Time.now(),
            f"{self.name}_head_pos",
            self.frame_id
        )
        rospy.loginfo(f"[{self.name}] Head at {head_pos.round(3)}")

        # If head control is enabled, adjust the pan and tilt based on marker position
        if self.enable_head_control:
            # Combine all corners and calculate the center of the marker
            all_corners = np.concatenate(corners, axis=1).reshape(-1, 2)
            avg_x = np.mean(all_corners[:, 0])
            avg_y = np.mean(all_corners[:, 1])

            rospy.loginfo(f"[{self.name}] Image Center: ({self.img_center_x:.2f}, {self.img_center_y:.2f})")
            rospy.loginfo(f"[{self.name}] Marker Center: ({avg_x:.2f}, {avg_y:.2f})")

            # Calculate the error in both axes
            error_x = self.img_center_x - avg_x  # Horizontal error (pan)
            error_y = self.img_center_y - avg_y  # Vertical error (tilt)

            rospy.loginfo(f"[{self.name}] Error (x): {error_x:.2f}, Error (y): {error_y:.2f}")

            # If using d435i (back-mounted camera), invert the horizontal error
            if self.name == "d435i":

                error_x = error_x  # Reverse pan error for the back-mounted camera
                error_y = -error_y  # Reverse tilt error for the back-mounted camera

            # Deadzone: Ignore smaller errors to prevent jitter
            error_x = 0 if abs(error_x) < 15 else error_x
            error_y = 0 if abs(error_y) < 15 else error_y

            # Apply scaling to make movements faster but prevent overshooting (reduce scaling)
            error_x *= 0.4  # Lower scaling factor for smoother pan movement
            error_y *= 0.4  # Lower scaling factor for smoother tilt movement

            rospy.loginfo(f"[{self.name}] Adjusted Error (x): {error_x:.2f}, Error (y): {error_y:.2f}")

            # Apply proportional control to update pan and tilt angles
            self.update_pid(error_x, error_y)

            # Publish the updated head position
            self.publish_head_position()

            rospy.loginfo(f"[{self.name}] Head pan: {self.current_pan:.3f}, tilt: {self.current_tilt:.3f}")







    # def image_callback(self, msg):
    #     if self.camera_matrix is None or self.dist_coeffs is None or self.img_center_x is None:
    #         return

    #     try:
    #         cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
    #     except Exception as e:
    #         rospy.logwarn(f"[{self.name}] Image conversion failed: {e}")
    #         return

    #     gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
    #     corners, ids, _ = aruco.detectMarkers(gray, self.aruco_dict)

    #     if ids is None or len(ids) == 0:
    #         rospy.loginfo(f"[{self.name}] No markers detected.")
    #         return

    #     retval, rvec, tvec = aruco.estimatePoseBoard(
    #         corners, ids, self.board, self.camera_matrix, self.dist_coeffs, None, None
    #     )

    #     if retval <= 0:
    #         rospy.loginfo(f"[{self.name}] Pose estimation failed.")
    #         return

    #     R, _ = cv2.Rodrigues(rvec)
    #     T = np.eye(4)
    #     T[:3, :3] = R
    #     quaternion = tf.transformations.quaternion_from_matrix(T)
    #     head_pos = R.dot(self.cube_to_head_offset) + tvec.flatten()

    #     self.tf_broadcaster.sendTransform(
    #         head_pos,
    #         quaternion,
    #         rospy.Time.now(),
    #         f"{self.name}_head_pos",
    #         self.frame_id
    #     )
    #     rospy.loginfo(f"[{self.name}] Head at {head_pos.round(3)}")

    #     if self.enable_head_control:
    #         all_corners = np.concatenate(corners, axis=1).reshape(-1, 2)
    #         avg_x = np.mean(all_corners[:, 0])
    #         avg_y = np.mean(all_corners[:, 1])

    #         error_x = self.img_center_x - avg_x
    #         error_y = self.img_center_y - avg_y

    #         error_x = 0 if abs(error_x) < 10 else error_x
    #         error_y = 0 if abs(error_y) < 20 else error_y

    #         self.update_pid(error_x, error_y)
    #         self.publish_head_position()
    #         rospy.loginfo(f"[{self.name}] Head pan: {self.current_pan:.3f}, tilt: {self.current_tilt:.3f}")

if __name__ == "__main__":
    rospy.init_node("multi_camera_aruco_head_tracker")
    try:
        hsrb_cam = ArUcoHeadDetector(
            name="hsrb",
            image_topic="/hsrb/head_rgbd_sensor/rgb/image_raw/compressed",
            camera_info_topic="/hsrb/head_rgbd_sensor/rgb/camera_info",
            frame_id="head_rgbd_sensor_link"
        )
    except Exception as e:
        rospy.logerr(f"Failed to init hsrb_cam: {e}")

    try:
        d435_cam = ArUcoHeadDetector(
            name="d435i",
            image_topic="/d435i/color/image_raw/compressed",
            camera_info_topic="/d435i/color/camera_info",
            frame_id="d435i_link"
        )
    except Exception as e:
        rospy.logerr(f"Failed to init d435_cam: {e}")

    rospy.spin()
