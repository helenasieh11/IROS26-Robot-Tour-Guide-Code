#!/usr/bin/env python3

import rospy
import math

import actionlib
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist, Point, PoseStamped, Quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal


from fiducial_msgs.msg import FiducialTransformArray
import tf.transformations #import euler_from_quaternion, quaternion_from_euler


from nav_msgs.msg import Odometry
import cv2.aruco as aruco
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Int32, Int32MultiArray  # Add this import

import trajectory_msgs.msg

import control_msgs.msg
import controller_manager_msgs.srv

from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import tf2_ros
import tf2_geometry_msgs  # Add this import to enable PoseStamped transforms

# Hand Camera Calibration command:  
# rosrun camera_calibration cameracalibrator.py --size 8x6 --square 0.026 image:=/hsrb/hand_camera/image_raw camera:=/hsrb/hand_camera
# /tmp/calibrationdata.tar.gz


class Odom:
    def __init__(self) :
        rospy.init_node("poster_docking", anonymous=True)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        
        self.starting_point_left=False
        self.marker_search_angle = 0

        self.docking_start = False

        self.linear_position_y=0.0

        ### For marker
        self.target_marker_found = False
        self.marker_update = False
        self.target_arrive_goal = False        
        self.docking_ready = False

        self.target_marker_x = 0.0
        self.target_marker_y = 0.0
        self.target_marker_z = 0.0
        
        self.target_marker_roll = 0.0
        self.target_marker_pitch = 0.0
        self.target_marker_yaw = 0.0


        self.cli = actionlib.SimpleActionClient('/move_base/move', MoveBaseAction)
        # wait for the action server to establish connection
        self.cli.wait_for_server()

        self.fiducial_sub = rospy.Subscriber("/fiducial_transforms" , FiducialTransformArray , self.fiducial_callback)
        self.bridge = CvBridge()       
       
        self.pub_robot_arm_control = rospy.Publisher('/hsrb/arm_trajectory_controller/command', trajectory_msgs.msg.JointTrajectory, queue_size=10)
        # wait to establish connection between the controller
        while self.pub_robot_arm_control.get_num_connections() == 0:
            rospy.sleep(0.1)

        # For Gripper Publish Topics
        self.pub_robot_gripper_control = rospy.Publisher(
            '/hsrb/gripper_controller/command',
            trajectory_msgs.msg.JointTrajectory, queue_size=10)
        # wait to establish connection between the controller
        while self.pub_robot_gripper_control.get_num_connections() == 0:
            rospy.sleep(0.1)
        
        # make sure the controller is running
        rospy.wait_for_service('/hsrb/controller_manager/list_controllers')
        list_controllers = rospy.ServiceProxy(
            '/hsrb/controller_manager/list_controllers',
            controller_manager_msgs.srv.ListControllers)
        gripper_running = False
        arm_running = False
       
        while gripper_running is False and arm_running is False:
            rospy.sleep(0.1)
            for c in list_controllers().controller:
                if c.name == 'gripper_controller' and c.state == 'running':
                    gripper_running = True
                if c.name == 'arm_trajectory_controller' and c.state == 'running':
                    arm_running = True
        
        
        self.pub_docking_status = rospy.Publisher('/robot_tour/docking_status', Int32, queue_size=10) # 0 = ready, 1 = docking, 2 = Docking done

        self.arm_traj = trajectory_msgs.msg.JointTrajectory()
        self.arm_traj.joint_names = ["arm_lift_joint", "arm_flex_joint",
                                "arm_roll_joint", "wrist_flex_joint", "wrist_roll_joint"]
        self.arm_p = trajectory_msgs.msg.JointTrajectoryPoint()
      
        self.gripper_traj = trajectory_msgs.msg.JointTrajectory()
        self.gripper_traj.joint_names = ["hand_motor_joint"]
        self.gripper_p = trajectory_msgs.msg.JointTrajectoryPoint()

        # Subscriber Topics
        self.enable_sub = rospy.Subscriber("/robot_tour/docking_start", Int32MultiArray, self.tour_mode_callback)
        # 0 = done or new [0 0 ]
        # 1 = dokcing  [1, poster_number]
        # 2 = ?? [2, 0]

        self.pub_docking_status.publish(Int32(data = 0)) # 0 = ready, 1 = docking, 2 = Docking done

    def fiducial_callback(self,data):
        #print(len(data.transforms))
        try:
            first_fiducial = data.transforms[0]
            #print(first_fiducial.fiducial_id)

            if first_fiducial.fiducial_id == self.target_poster_id:
                self.target_marker_found = True
                rospy.logwarn_once("Found the target_poster.")
                rospy.logwarn_once(first_fiducial.transform)

                # Prepare the marker pose in the camera frame
                marker_pose_cam = PoseStamped()
                marker_pose_cam.header.stamp = rospy.Time.now()
                marker_pose_cam.header.frame_id = data.header.frame_id  # usually camera_link or similar
                marker_pose_cam.pose.position.x = first_fiducial.transform.translation.x
                marker_pose_cam.pose.position.y = first_fiducial.transform.translation.y
                marker_pose_cam.pose.position.z = first_fiducial.transform.translation.z
                marker_pose_cam.pose.orientation = first_fiducial.transform.rotation

                try:
                    # Transform marker pose to map frame
                    marker_pose_map = self.tf_buffer.transform(marker_pose_cam, "map", rospy.Duration(1.0))
                    self.target_marker_x = marker_pose_map.pose.position.x
                    self.target_marker_y = marker_pose_map.pose.position.y
                    self.target_marker_z = marker_pose_map.pose.position.z

                    quat = (
                        marker_pose_map.pose.orientation.x,
                        marker_pose_map.pose.orientation.y,
                        marker_pose_map.pose.orientation.z,
                        marker_pose_map.pose.orientation.w
                    )
                    self.target_marker_roll, self.target_marker_pitch, self.target_marker_yaw = tf.transformations.euler_from_quaternion(quat)

                    self.marker_update = True
                except Exception as e:
                    rospy.logwarn("TF transform to map failed: %s", str(e))
                    self.marker_update = False

            else:
                pass

        except:
            pass

    def tour_mode_callback(self,msg):
        rate = rospy.Rate(10)
        # Create trajectory message

        docking_mode = msg.data[0] # 0: not docking, 1: 
        target_marker_ID = msg.data[1]

        if docking_mode == 1:  # data is 1, docking mode
            
            self.target_poster_id = msg.data[1]

            
            '''
            #For gripper
            self.gripper_p.positions = [1.5708]
            self.gripper_p.velocities = [0]
            self.gripper_p.effort = [0.1]
            self.gripper_p.time_from_start = rospy.Duration(3)
            self.gripper_traj.points = [self.gripper_p]
            self.pub_robot_gripper_control.publish(self.gripper_traj)
            rospy.sleep(3.5)  # Ensuring movement completes before sending the ready signal


            # For arm gestures
            self.arm_p.positions = [0.01, 0.0, 0.0, -1.5708, 1.5708]
            self.arm_p.velocities = [0, 0, 0, 0, 0]
            self.arm_p.time_from_start = rospy.Duration(3)
            self.arm_traj.points = [self.arm_p]
            # Publish command
            self.pub_robot_arm_control.publish(self.arm_traj)
            rospy.sleep(3.5)  # Ensuring movement completes
            '''
           
            self.docking_start = True
            self.target_arrive_goal = False

            
            self.pub_docking_status.publish(Int32(data = 1)) # 0 = ready, 1 = docking, 2 = Docking done

            rate = rospy.Rate(10)
            while not rospy.is_shutdown() and self.docking_start:   
                if not self.target_marker_found:
                    #robot should rotate to search for marker at this point.
                    rospy.logwarn("No fiducial detected. Rotating robot -30 and 30 degrees to search for marker.")
                    # Rotate in steps until self.dataflag becomes True
                    angle_list = [-15, -15, +15, +15, +15, +15]

                                    
                    pose = PoseStamped()
                    pose.header.stamp = rospy.Time.now()
                    pose.header.frame_id = "base_link"
                    pose.pose.position = Point(0, 0, 0)                        
                    quat = tf.transformations.quaternion_from_euler(0, 0, math.radians(angle_list[self.marker_search_angle]))
                    pose.pose.orientation = Quaternion(*quat)
                    roate_body = MoveBaseGoal()
                    roate_body.target_pose = pose

                    self.marker_search_angle +=1
                    if self.marker_search_angle >= len(angle_list):
                        self.marker_search_angle = 0


                    self.cli.send_goal(roate_body) # does this make it move?
                    # wait for the action server to complete the order
                    self.cli.wait_for_result() 

     
                else: # once found marker, need to go goal position
                    if self.linear_position_y > 0:
                        self.starting_point_left = True
                    else:
                        self.starting_point_left = False
                   
                    if self.marker_update == True and not self.target_arrive_goal:
                        # home spot
                        pose_poster = PoseStamped()
                        pose_poster.header.stamp = rospy.Time.now()
                        pose_poster.header.frame_id = "map"

                        # Calculate approach direction based on marker orientation (yaw)
                        # Approach from behind the marker, offset by 0.8m along the marker's local y-axis
                        approach_distance = 0.8
                        # The marker's yaw is in self.target_marker_yaw (in radians)
                        # Compute offset in map frame
                        offset_x = -approach_distance * math.sin(self.target_marker_yaw)
                        offset_y = approach_distance * math.cos(self.target_marker_yaw)

                        # Optionally, flip approach side if needed
                        if self.starting_point_left:
                            pose_poster.pose.position.x = self.target_marker_x + offset_x
                            pose_poster.pose.position.y = self.target_marker_y + offset_y
                        else:
                            pose_poster.pose.position.x = self.target_marker_x - offset_x
                            pose_poster.pose.position.y = self.target_marker_y - offset_y
                        pose_poster.pose.position.z = 0

                        # Rotate 180 degrees from marker yaw at the dock stop
                        dock_yaw = self.target_marker_yaw + math.radians(270)
                        quat = tf.transformations.quaternion_from_euler(0, 0, dock_yaw)
                        pose_poster.pose.orientation = Quaternion(*quat)

                        rospy.logwarn_once(f"Pose position: {pose_poster.pose.position}, Quaternion: {quat}")

                        goal_target_poster = MoveBaseGoal()
                        goal_target_poster.target_pose = pose_poster

                        rospy.logwarn_once(str(goal_target_poster))

                        self.cli.send_goal(goal_target_poster) # Send the goal to the navigation server
                        self.cli.wait_for_result()              # Wait until the goal is reached or a timeout occurs
                        rospy.logwarn_once("here")
                        print("Docking Done")

                        #initilize variables used in the while loop       
                        self.pub_docking_status.publish(Int32(data = 2)) # 0 = ready, 1 = docking, 2 = Docking done
                        
                        
                        self.marker_update = False
                        self.target_arrive_goal = False
                        self.target_marker_found = False
                        self.docking_start = False

    
                        
                        ### 
                        ### rostopic pub /robot_tour/docking_start std_msgs/Int32MultiArray
                        ###

                        # Optionally, also publish the pose for RViz goal visualization
                        #self.pub_hsr_goal.publish(pose_poster)

                    else:
                        pass
                        

                    #self.cli.send_goal(goal)
                    #self.cli.wait_for_result()

                

                rate.sleep()


            self.docking_start = False
            self.target_marker_found = False
            self.marker_update  = False
            self.target_arrive_goal = True


            print("Explain gestures")
            # For arm gestures
            self.arm_p.positions = [0.01, 0.0, -1.5708, -1.5708, 0.0]
            self.arm_p.velocities = [0, 0, 0, 0, 0]
            self.arm_p.time_from_start = rospy.Duration(3)
            self.arm_traj.points = [self.arm_p]
            self.pub_robot_arm_control.publish(self.arm_traj)
            rospy.sleep(3.5)  # Ensuring movement completes before sending the ready signal


            #For gripper
            self.gripper_p.positions = [0]
            self.gripper_p.velocities = [0]
            self.gripper_p.effort = [0.1]
            self.gripper_p.time_from_start = rospy.Duration(3)
            self.gripper_traj.points = [self.gripper_p]
            self.pub_robot_gripper_control.publish(self.gripper_traj)
            rospy.sleep(3.5)  # Ensuring movement completes before sending the ready signal


            self.pub_docking_status.publish(Int32(data = 0)) # 0 = ready, 1 = docking, 2 = Docking done



        else: # docking_mode != 0
            self.docking_start = False
            self.target_marker_found = False
            self.marker_update  = False
            self.target_arrive_goal = False

            print("Arm trajectory published.")
            
            self.pub_docking_status.publish(Int32(data = 0)) # 0 = ready, 1 = docking, 2 = Docking done
            

        
        

def main():
    try:
        #rospy.init_node("tour_mode_docking_listener", anonymous=True)
        centering=Odom()
        rate= rospy.Rate(10)
        rospy.spin()
        
    except rospy.ROSInterruptException:
        pass

if __name__=="__main__":
    main()