#!/usr/bin/env python3
import rospy
import cv2
import numpy as np
import tf
import time
import mediapipe as mp

from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage, Image, CameraInfo
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class HumanTracker:
    tracked_camera = None
    last_seen = 0
    timeout_sec = 3.0

    @classmethod
    def update(cls, camera_name):
        now = time.time()
        if cls.tracked_camera is None or now - cls.last_seen > cls.timeout_sec:
            cls.tracked_camera = camera_name
            cls.last_seen = now
            return True
        elif cls.tracked_camera == camera_name:
            cls.last_seen = now
            return True
        return False

    @classmethod
    def is_lost(cls):
        return time.time() - cls.last_seen > cls.timeout_sec

class PoseTFPublisher:
    def __init__(self, name, image_topic, depth_topic, info_topic, frame_id):

        self.visualize = True

        # Buffer for storing positions and orientations
        self.tf_buffer_size = 5
        self.position_buffer = []
        self.orientation_buffer = []


        self.name = name
        self.frame_id = frame_id
        self.bridge = CvBridge()
        self.tf_broadcaster = tf.TransformBroadcaster()

        self.camera_matrix = None
        self.img_center_x = None
        self.img_center_y = None

        self.depth_image = None

        self.pan_kp = 0.00013 #0.00005
        self.tilt_kp = 0.00013
        self.pan_min, self.pan_max = -1.2, 1.2
        self.tilt_min, self.tilt_max = -0.5, 0.5
        self.current_pan, self.current_tilt = 0.0, 0.5

        self.pose = mp.solutions.pose.Pose(static_image_mode=False, model_complexity=1)
        self.face_detector = mp.solutions.face_detection.FaceDetection(model_selection=1, min_detection_confidence=0.6)

        rospy.Subscriber(image_topic, CompressedImage, self.image_callback, queue_size=10)
        rospy.Subscriber(depth_topic, Image, self.depth_callback, queue_size=10)
        rospy.Subscriber(info_topic, CameraInfo, self.camera_info_callback, queue_size=10)

        self.head_pub = rospy.Publisher(
            '/hsrb/head_trajectory_controller/command',
            JointTrajectory, queue_size=10
        )

        rospy.Timer(rospy.Duration(0.5), self.idle_check)

    def camera_info_callback(self, msg):
        self.camera_matrix = np.array(msg.K).reshape((3, 3))
        self.img_center_x = msg.width / 2
        self.img_center_y = msg.height / 2

    def depth_callback(self, msg):
        try:
            if msg.encoding == '16UC1':
                self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough') / 1000.0
            elif msg.encoding == '32FC1':
                self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            rospy.logwarn(f"[{self.name}] Depth conversion error: {e}")

    def get_depth(self, px, py):
        if self.depth_image is None:
            return np.nan
        h, w = self.depth_image.shape
        if not (0 <= px < w and 0 <= py < h):
            return np.nan
        z = self.depth_image[py, px]
        if z <= 0 or np.isnan(z):
            region = self.depth_image[max(0, py - 2):py + 3, max(0, px - 2):px + 3]
            region = region[np.isfinite(region) & (region > 0)]
            return np.mean(region) if region.size > 0 else np.nan
        return z

    def image_callback(self, msg):
        if self.camera_matrix is None or self.depth_image is None:
            return

        try:
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logwarn(f"[{self.name}] Image conversion failed: {e}")
            return

        rgb_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB)
        results = self.pose.process(rgb_image)
        face_results = self.face_detector.process(rgb_image)

        if not results.pose_landmarks or not face_results.detections:
            # rospy.logwarn_throttle(5, f"[{self.name}] No pose or face detected.")
            return

        if not HumanTracker.update(self.name):
            return

        landmarks = results.pose_landmarks.landmark
        l_hip = landmarks[mp.solutions.pose.PoseLandmark.LEFT_HIP]
        r_hip = landmarks[mp.solutions.pose.PoseLandmark.RIGHT_HIP]
        l_shoulder = landmarks[mp.solutions.pose.PoseLandmark.LEFT_SHOULDER]
        r_shoulder = landmarks[mp.solutions.pose.PoseLandmark.RIGHT_SHOULDER]

        h, w = cv_image.shape[:2]

        # Face center from detection bbox
        face = face_results.detections[0]
        bbox = face.location_data.relative_bounding_box
        center_x = bbox.xmin + bbox.width / 2
        center_y = bbox.ymin + bbox.height / 2

        px_face = int(center_x * w)
        py_face = int(center_y * h)
        z_face = self.get_depth(px_face, py_face)

        px_hip = int(((l_hip.x + r_hip.x) / 2) * w)
        py_hip = int(((l_hip.y + r_hip.y) / 2) * h)
        z_hip = self.get_depth(px_hip, py_hip)

        fx, fy = self.camera_matrix[0, 0], self.camera_matrix[1, 1]
        cx, cy = self.camera_matrix[0, 2], self.camera_matrix[1, 2]

        yaw, pitch, roll = 0.0, 0.0, 0.0

        if l_shoulder.visibility > 0.5 and r_shoulder.visibility > 0.5:
            shoulder_dx = r_shoulder.x - l_shoulder.x
            shoulder_dy = r_shoulder.y - l_shoulder.y
            yaw = -np.arctan2(shoulder_dx, shoulder_dy)
            roll = -np.arctan2(shoulder_dy, shoulder_dx)

        if l_hip.visibility > 0.5 and r_hip.visibility > 0.5:
            mid_hip_x = (l_hip.x + r_hip.x) / 2
            mid_hip_y = (l_hip.y + r_hip.y) / 2
            dx = mid_hip_x - center_x
            dy = mid_hip_y - center_y
            pitch = np.arctan2(dy, dx) - np.pi / 2

        quat = tf.transformations.quaternion_from_euler(-yaw, pitch, roll, axes='sxyz')
        # quat = tf.transformations.quaternion_from_euler(roll, pitch, yaw, axes='sxyz')
        # quat = tf.transformations.quaternion_from_euler(-yaw, pitch, roll, axes='sxyz')

        if not np.isnan(z_face):
            x = (px_face - cx) * z_face / fx
            y = (py_face - cy) * z_face / fy

            self.add_to_filter(np.array([x, y, z_face]), quat)

        # If there is enough data in the buffer, publish the transform
        if len(self.position_buffer) >= self.tf_buffer_size:
            filt_pos, filt_quat = self.get_filtered_transform()

            # Publish the filtered transform
            self.tf_broadcaster.sendTransform(
                filt_pos,
                filt_quat,
                rospy.Time.now(),
                "human_face",
                self.frame_id
            )

            error_x = self.img_center_x - px_face
            error_y = self.img_center_y - py_face

            error_x = 0 if abs(error_x) < 10 else error_x
            error_y = 0 if abs(error_y) < 20 else error_y

            if abs(error_x) > 5 or abs(error_y) > 5:
                self.update_pid(error_x, error_y)
                self.publish_head_position()

    def update_pid(self, error_x, error_y):
        self.current_pan = np.clip(self.current_pan + self.pan_kp * error_x, self.pan_min, self.pan_max)
        self.current_tilt = np.clip(self.current_tilt + self.tilt_kp * error_y, self.tilt_min, self.tilt_max)

    def publish_head_position(self):
        traj = JointTrajectory()
        traj.header.stamp = rospy.Time.now()
        traj.joint_names = ["head_pan_joint", "head_tilt_joint"]

        point = JointTrajectoryPoint()
        if self.name == "d435i":
            point.positions = [self.current_pan, -self.current_tilt]
        else:
            point.positions = [self.current_pan, self.current_tilt]

        point.velocities = [0.0, 0.0]
        point.time_from_start = rospy.Duration(0.2)

        traj.points.append(point)
        self.head_pub.publish(traj)

    def idle_check(self, _):
        # Check if this camera is currently tracking and if the human is lost
        if HumanTracker.tracked_camera == self.name and HumanTracker.is_lost():
            # If the head is not centered, reset it to the default position
            if abs(self.current_pan) > 0.01 or abs(self.current_tilt - 0.5) > 0.01:
                rospy.loginfo(f"[{self.name}] Human lost. Resetting head to center.")
                self.current_pan = 0.0
                self.current_tilt = 0.2
                self.publish_head_position()
    
    def add_to_filter(self, position, orientation):
        self.position_buffer.append(position)
        self.orientation_buffer.append(orientation)

        if len(self.position_buffer) > self.tf_buffer_size:
            self.position_buffer.pop(0)
            self.orientation_buffer.pop(0)

    def get_filtered_transform(self):
        avg_pos = np.mean(self.position_buffer, axis=0)
        avg_quat = self.average_quaternions(self.orientation_buffer)
        return avg_pos, avg_quat

    def average_quaternions(self, quaternions):
        A = np.array(quaternions)
        avg = np.mean(A, axis=0)
        return avg / np.linalg.norm(avg)


if __name__ == "__main__":
    rospy.init_node("multi_camera_pose_head_tracker")

    try:
        hsrb_cam = PoseTFPublisher(
            name="hsrb",
            image_topic="/hsrb/head_rgbd_sensor/rgb/image_raw/compressed",
            depth_topic="/hsrb/head_rgbd_sensor/depth_registered/image_raw",
            info_topic="/hsrb/head_rgbd_sensor/rgb/camera_info",
            frame_id="head_rgbd_sensor_link"
        )
    except Exception as e:
        rospy.logerr(f"Failed to init hsrb_cam: {e}")

    try:
        d435_cam = PoseTFPublisher(
            name="d435i",
            image_topic="/d435i/color/image_raw/compressed",
            depth_topic="/d435i/aligned_depth_to_color/image_raw",
            info_topic="/d435i/color/camera_info",
            frame_id="d435i_link"
        )
    except Exception as e:
        rospy.logerr(f"Failed to init d435_cam: {e}")

    rospy.spin()
