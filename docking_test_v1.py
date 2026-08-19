import rospy
from std_msgs.msg import String, Int32MultiArray
from sensor_msgs.msg import CompressedImage
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
import cv2
import cv2.aruco
import numpy as np
import cv_bridge
import trajectory_msgs.msg
import controller_manager_msgs.srv


class ArUcoDocking:
    def __init__(self):
        rospy.init_node("aruco_docking_node", anonymous=True)
        self.cmd_pub = rospy.Publisher("/hsrb/command_velocity", Twist, queue_size=10)
        self.pose_pub = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=10)  # SLAM reset
        self.status_pub = rospy.Publisher("/docking_status", String, queue_size=10)  # New status topic
        self.enable_sub = rospy.Subscriber("/robot_tour/tour_mode", Int32MultiArray, self.target_callback)
        self.image_sub = rospy.Subscriber("/hsrb/hand_camera/image_raw/compressed", CompressedImage, self.image_callback)
        self.pub_arm_gesture_control = rospy.Publisher('/hsrb/arm_trajectory_controller/command',
                          trajectory_msgs.msg.JointTrajectory, queue_size=10)
    

        self.target_marker_ids = set()  # Dynamically updated target IDs
        self.bridge = cv_bridge.CvBridge()

        # PID Controller Parameters
        self.Kp_rot = 0.002  # Reduce proportional gain to lessen oscillation
        self.Ki_rot = 0.0    # Disable integral term to avoid windup/shake
        self.Kd_rot = 0.003  # Increase derivative gain to dampen oscillation
        self.Kp_move = 0.8
        self.Ki_move = 0.05
        self.Kd_move = 0.1

        self.prev_rot_error = 0
        self.prev_dist_error = 0
        self.integral_rot = 0
        self.integral_dist = 0

    def target_callback(self, msg):
        # Create trajectory message
        print("Received tour mode message:", msg.data, type(msg.data))
        print("Received tour mode:", msg.data[0], "target marker IDs:", msg.data[1])
        traj = trajectory_msgs.msg.JointTrajectory()
        traj.joint_names = ["arm_lift_joint", "arm_flex_joint",
                            "arm_roll_joint", "wrist_flex_joint", "wrist_roll_joint"]
        
        p = trajectory_msgs.msg.JointTrajectoryPoint()
        
        """ Updates target ArUco marker IDs dynamically from an array """
        
        # Tour mode: 
        # 0 = Driving, 
        # 1 = Docking, 
        # 2 = Explanation

        if msg.data[0] == 1:
            p.positions = [0.01, 0.0, 0.0, -1.5708, 1.5708]  # Docking mode
            # Handle both single int and list of ints for marker IDs
            if isinstance(msg.data[1], list):
                self.target_marker_ids = set(msg.data[1])
            else:
                self.target_marker_ids = {msg.data[1]}
            print(self.target_marker_ids)
            rospy.loginfo(f"Updated target marker IDs: {self.target_marker_ids}")        
        else:
            p.positions = [0.01, 0.0, -1.5708, -1.5708, 0.0]  # Explanation mode

        p.velocities = [0, 0, 0, 0, 0]
        p.time_from_start = rospy.Duration(3)
        traj.points = [p]
        
        # Publish command
        self.pub_arm_gesture_control.publish(traj)
        rospy.loginfo("Arm trajectory published.")

        rospy.sleep(3.5)  # Ensuring movement completes before sending the ready signal
        self.status_pub.publish("ready")

    def image_callback(self, msg):
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            self.process_image(frame)
        except Exception as e:
            rospy.logerr(f"Error processing image: {e}")

    def process_image(self, frame):
        if not self.target_marker_ids:
            rospy.logwarn("Waiting for valid marker IDs from /docking_enable...")
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
        parameters = cv2.aruco.DetectorParameters()
        corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

        if ids is not None:
            #print("Detected IDs:", ids.flatten())
            valid_corners = [c for i, c in zip(ids.flatten(), corners) if i in self.target_marker_ids]
            #print("Valid corners:", valid_corners)
            if valid_corners:
                self.pid_control_docking(valid_corners)

    def pid_control_docking(self, corners):
        twist = Twist()
        center_x = sum(c[0][0] for c in corners[0]) / len(corners[0])
        
        # Estimate distance to marker using marker size in image (simple pinhole model)
        # Assume marker real size (in meters)
        MARKER_REAL_SIZE = 0.10  # 10 cm, adjust as needed

        # Calculate perceived marker width in pixels
        marker_corners = corners[0][0]  # shape: (4, 2)
        pixel_width = np.linalg.norm(marker_corners[0] - marker_corners[1])

        # Camera focal length in pixels (approximate, adjust for your camera)
        FOCAL_LENGTH = 600  # example value, calibrate for your camera

        # Distance estimation (Z = f*W_real/W_pixel)
        if pixel_width > 0:
            estimated_distance = (FOCAL_LENGTH * MARKER_REAL_SIZE) / pixel_width
        else:
            estimated_distance = 0

        dist_error = estimated_distance - 1.0  # Error from 1m

        # PD Control for Rotation (no integral term)
        rot_error = 320 - center_x  # Reverse sign to correct rotation direction
        rot_derivative = rot_error - self.prev_rot_error
        twist.angular.z = (self.Kp_rot * rot_error) + (self.Kd_rot * rot_derivative)
        twist.angular.z = max(min(twist.angular.z, 1.0), -1.0)  # Limit angular.z to [-1, 1]

        # PD Control for Forward Movement (no integral term)
        move_derivative = dist_error - self.prev_dist_error
        twist.linear.x = (self.Kp_move * dist_error) + (self.Kd_move * move_derivative)
        twist.linear.x = max(min(twist.linear.x, 0.1), -0.1)  # Limit linear.x to [-0.1, 0.1]

        print(f"Rotation Error: {rot_error}, Derivative: {rot_derivative}, Distance Error: {dist_error}")
        print(f"Twist.linear.x: {twist.linear.x}, Twist.angular.z: {twist.angular.z}")

        # Docking Complete: Initialize SLAM & Publish Status
        # if abs(dist_error) < 0.05:  # Within 5cm of target distance
        #     self.initialize_slam()
        #     self.publish_docking_status()

        self.prev_rot_error = rot_error
        self.prev_dist_error = dist_error

        self.cmd_pub.publish(twist)

    def initialize_slam(self):
        """ Resets SLAM localization after docking """
        pose_msg = PoseWithCovarianceStamped()
        
        # Set new estimated pose (modify for actual docking location)
        pose_msg.pose.pose.position.x = 0.0
        pose_msg.pose.pose.position.y = 0.0
        pose_msg.pose.pose.orientation.z = 0.0
        
        self.pose_pub.publish(pose_msg)
        rospy.loginfo("SLAM localization reset after docking.")

    def publish_docking_status(self):
        """ Publishes docking status to signal other nodes """
        self.status_pub.publish("Docked")
        rospy.loginfo("Docking complete! Published status.")

    def run(self):
        rospy.spin()

if __name__ == "__main__":
    node = ArUcoDocking()
    node.run()
