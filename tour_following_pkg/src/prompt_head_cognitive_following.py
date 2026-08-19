#!/usr/bin/env python3

import rospy
import cv2
import time
import math
import mediapipe as mp
import numpy as np
from std_msgs.msg import Bool, Float32
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# This node tracks the head pose of a user and measures the reaction time when the head reaches a specific angle.
class HeadPoseReactionNode:
    def __init__(self):
        rospy.init_node('head_pose_reaction_node')

        self.angle_target = rospy.get_param('~angle_target', 180)  # degrees
        self.angle_threshold = rospy.get_param('~angle_threshold', 10)

        # Initialize the CvBridge to convert ROS images to OpenCV format
        self.bridge = CvBridge()
        self.active = False
        self.last_yaw = None
        self.triggered = False
        self.start_time = None
        
        # Initialize MediaPipe Face Mesh
        self.mp_face_mesh = mp.solutions.face_mesh
        self.face_mesh = self.mp_face_mesh.FaceMesh(static_image_mode=False, max_num_faces=1)
        self.mp_drawing = mp.solutions.drawing_utils

        # Subscribe to the head prompt topic and image topic for hsrb rgb camera
        rospy.Subscriber('/robot_tour/head_prompt', Bool, self.prompt_callback)
        rospy.Subscriber('/hsrb/head_rgbd_sensor/rgb/image_raw', Image, self.image_callback)
        self.reaction_time_pub = rospy.Publisher('/reaction_time', Float32, queue_size=1)

        rospy.loginfo("Waiting for /robot_tour/head_prompt to start head pose measurement...")

    # Callback function for the head prompt topic
    def prompt_callback(self, msg):
        # If the message data is True, start tracking head pose and start timer
        if msg.data:
            rospy.loginfo("head_prompt=True received. Starting head pose tracking.")
            self.active = True
            self.last_yaw = None
            self.triggered = False
            self.start_time = time.time()  # Start timer here
            rospy.loginfo("Timer started.")

        # If the message data is False, stop tracking head pose
        else:
            rospy.loginfo("head_prompt=False received. Stopping tracking.")
            self.active = False

    # Callback function for the image topic   
    def image_callback(self, msg):
        # If the node is not active, do nothing
        if not self.active:
            return

        # Convert the ROS image message to OpenCV format
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        image_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = self.face_mesh.process(image_rgb)

        # If no face landmarks are detected, log a message and return
        if not results.multi_face_landmarks:
            rospy.loginfo_throttle(5, "No face detected")
            return

        rospy.loginfo_throttle(1, "Face detected")

        # Get the first detected face landmarks
        landmarks = results.multi_face_landmarks[0].landmark

        # 3D model points and corresponding 2D image points (landmark indices)
        model_points = np.array([
            (0.0, 0.0, 0.0),       # Nose tip
            (0.0, -330.0, -65.0),  # Chin
            (-225.0, 170.0, -135.0),  # Left eye corner
            (225.0, 170.0, -135.0),   # Right eye corner
            (-150.0, -150.0, -125.0),  # Left mouth corner
            (150.0, -150.0, -125.0)   # Right mouth corner
        ], dtype=np.float64)

        idxs = [1, 152, 33, 263, 61, 291]  # landmark indices

        # Ensure the indices are within the range of landmarks
        h, w, _ = frame.shape
        image_points = np.array([(landmarks[i].x * w, landmarks[i].y * h) for i in idxs], dtype=np.float64)

        # If the number of image points is less than 6, log a warning and return
        focal_length = w
        center = (w / 2, h / 2)
        camera_matrix = np.array([
            [focal_length, 0, center[0]],
            [0, focal_length, center[1]],
            [0, 0, 1]
        ], dtype=np.float64)

        dist_coeffs = np.zeros((4, 1))  # Assuming no lens distortion

        # Solve PnP to get the rotation vector and translation vector
        success, rotation_vector, _ = cv2.solvePnP(
            model_points, image_points, camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_ITERATIVE
        )

        # If PnP could not be solved, log a warning and return
        if not success:
            rospy.logwarn("Could not solve PnP for head pose")
            return

        # Convert the rotation vector to a rotation matrix and then to Euler angles
        rotation_matrix, _ = cv2.Rodrigues(rotation_vector)
        yaw, pitch, roll = self.rotationMatrixToEulerAngles(rotation_matrix)

        rospy.loginfo(f"Head rotation angles — Yaw: {yaw:.2f}°, Pitch: {pitch:.2f}°, Roll: {roll:.2f}°")

        # # Start timer when active and no timer is running
        # if self.start_time is None:
        #     self.start_time = time.time()
        #     rospy.loginfo("Timer started.")

        # Stop timer when yaw reaches ±angle_target ± threshold
        yaw_abs = abs(yaw)
        if not self.triggered and abs(yaw_abs - self.angle_target) <= self.angle_threshold:
            reaction_time = time.time() - self.start_time
            rospy.loginfo(f"Head reached ±{self.angle_target}° ±{self.angle_threshold}°. Reaction time: {reaction_time:.3f} s")
            self.reaction_time_pub.publish(Float32(reaction_time))
            self.triggered = True
            self.active = True  # Stop further processing
            rospy.signal_shutdown("Reaction time measured, shutting down node.")

    # Convert rotation matrix to Euler angles (yaw, pitch, roll)
    def rotationMatrixToEulerAngles(self, R):
        sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
        singular = sy < 1e-6

        # If not singular, use the standard equations
        if not singular:
            x = math.atan2(R[2, 1], R[2, 2])
            y = math.atan2(-R[2, 0], sy)
            z = math.atan2(R[1, 0], R[0, 0])
        else:
            x = math.atan2(-R[1, 2], R[1, 1])
            y = math.atan2(-R[2, 0], sy)
            z = 0

        # return yaw (z), pitch (y), roll (x)
        return math.degrees(z), math.degrees(y), math.degrees(x)

    # Calculate the absolute difference between two angles
    def angle_diff(self, a, b):
        d = (a - b + 180) % 360 - 180
        return abs(d)

# Ensure the node is run as a script
if __name__ == '__main__':
    import numpy as np

    # Initialize the ROS node and start the HeadPoseReactionNode
    try:
        HeadPoseReactionNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
