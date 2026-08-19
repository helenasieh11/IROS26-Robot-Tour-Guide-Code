#!/usr/bin/env python3
# Copyright (C) 2016 Toyota Motor Corporation
#rosbag record /hsrb/mavric/speech_result /engagement_detector/value /hsrb/head_rgbd_sensor/rgb/image_raw/compressed /usb_cam/image_raw/compressed
import actionlib
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Quaternion, Pose2D

from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import Float32MultiArray, Bool, Int32, String, Float32
import trajectory_msgs.msg
import controller_manager_msgs.srv
import math 

from tmc_msgs.msg import Voice

import rospy
import tf.transformations
import csv
from statistics import mean 
# input goal pose
spot_home = [0.1, 0.0, 0] # Unit: meter meter rad
spot_base = [0.55, 0, 0]
spot_base_final = [0.55, 0, 3.141]
#spot_start_intro = [0.45, 12.079, 0.06]
spot_start_intro = [0.27, 11.79, 1.5]
spot_SAM_lab = [0.035, 9.211, 0.048]
spot_mavric_lab = [0.703, 0.226, 0.006]
spot_lab_3 = [1.037, -7.915, 0.010]
spot_lab_4 = [1.170, -16.541, -0.029]
#spot



sensor_sampling_rate = 10 #unit = milliseconds 

speech = ["Welcome to MAVRIC : Michigan Autonomous Vehicle Research Intergroup Collaboration. MAVRIC is a cross-campus multidisciplinary collaboration to study Autonomous Vehicles at the University of Michigan. MAVRIC represents a truly multidisciplinary approach to studying Autonomous Vehicles.", "test 111", "test 222", "test 333"]

# def pose2d_to_pose_stamped(pose2d):  /###????

class waypoint_navigation_node():
    #############################################################
    # Helper Method: Transform pose2D to Map Coordinates
    #############################################################
    def transform_pose2d_to_map(self, pose2d):
        # Replace these offset values with your actual calibration values.
        x_offset = 1.0   # meters (example)
        y_offset = 2.0   # meters (example)
        return (pose2d.x + x_offset, pose2d.y + y_offset)





    #############################################################
    # Subscriber Functions
    #############################################################
    
    def sub_speech_result_callback(self, msg):
        self.speech_result = msg.data


    def sub_pose2D_result_callback(self, msg):
        #print(msg)
        self.pose2D_result = msg
        #print(self.pose2D_result, self.pose2D_result.x, self.pose2D_result.y)  
    
    def sub_tour_state_callback(self, msg):
        if msg.data == self.tour_state: # check duplicate state
            return
        
        self.tour_state = msg.data

        # if self.tour_state == "start":
        #     # go to start position
        #     cli.send_goal(waypoint[0])


    #############################################################
    # Main Loop
    #############################################################
    def __init__(self):
        #############################################################
        # Global Variables
        #############################################################
        #example: self.dx_1_read_position_data = 0
        # fill ROS message
        # initialize action client

        self.visitor_preference = 0.5 # Visitor's preference 
        self.speech_result = ''
        self.engagement_detector_value = 0.0
        self.list_engagement_detector_value = []
        self.engagement_detector_flag = False
        self.tour_state = ""

        self.pose2D_result = Pose2D()
       
        cli = actionlib.SimpleActionClient('/move_base/move', MoveBaseAction)

        # wait for the action server to establish connection
        cli.wait_for_server()

    

        ## need to clear to mmake pose msgs.
        pose_0 = PoseStamped()
        pose_0.header.stamp = rospy.Time.now()
        pose_0.header.frame_id = "map"
        pose_0.pose.position = Point(spot_home[0], spot_home[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_home[2])
        pose_0.pose.orientation = Quaternion(*quat)

        goal_0 = MoveBaseGoal()
        goal_0.target_pose = pose_0

        pose_1 = PoseStamped()
        pose_1.header.stamp = rospy.Time.now()
        pose_1.header.frame_id = "map"
        pose_1.pose.position = Point(spot_base[0], spot_base[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_base[2])
        pose_1.pose.orientation = Quaternion(*quat)

        goal_1 = MoveBaseGoal()
        goal_1.target_pose = pose_1


        pose_2 = PoseStamped()
        pose_2.header.stamp = rospy.Time.now()
        pose_2.header.frame_id = "map"
        pose_2.pose.position = Point(spot_start_intro[0], spot_start_intro[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_start_intro[2])
        pose_2.pose.orientation = Quaternion(*quat)
        
        goal_2 = MoveBaseGoal()
        goal_2.target_pose = pose_2

        pose_3 = PoseStamped()
        pose_3.header.stamp = rospy.Time.now()
        pose_3.header.frame_id = "map"
        pose_3.pose.position = Point(spot_SAM_lab[0], spot_SAM_lab[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_SAM_lab[2])
        pose_3.pose.orientation = Quaternion(*quat)
        
        goal_3 = MoveBaseGoal()
        goal_3.target_pose = pose_3

        pose_4 = PoseStamped()
        pose_4.header.stamp = rospy.Time.now()
        pose_4.header.frame_id = "map"
        pose_4.pose.position = Point(spot_mavric_lab[0], spot_mavric_lab[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_mavric_lab[2])
        pose_4.pose.orientation = Quaternion(*quat)
        
        goal_4 = MoveBaseGoal()
        goal_4.target_pose = pose_4

        pose_5 = PoseStamped()
        pose_5.header.stamp = rospy.Time.now()
        pose_5.header.frame_id = "map"
        pose_5.pose.position = Point(spot_lab_3[0], spot_lab_3[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_lab_3[2])
        pose_5.pose.orientation = Quaternion(*quat)

        goal_5 = MoveBaseGoal()
        goal_5.target_pose = pose_5

        pose_6 = PoseStamped()
        pose_6.header.stamp = rospy.Time.now()
        pose_6.header.frame_id = "map"
        pose_6.pose.position = Point(spot_lab_3[0], spot_base_final[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_base_final[2])
        pose_6.pose.orientation = Quaternion(*quat)

        goal_6 = MoveBaseGoal()
        goal_6.target_pose = pose_6

        waypointP = [pose_0, pose_1, pose_2, pose_3, pose_4, pose_5, pose_6, pose_0]
        waypointG = [goal_0, goal_1, goal_2, goal_3, goal_4, goal_5, goal_6, goal_0]

        #waypointP = [pose_0, pose_1, pose_2, pose_6, pose_0]
        #waypointG = [goal_0, goal_1, goal_2, goal_6, goal_0]


    
        speech_msg = Voice()
        speech_msg.language = 1 


        #############################################################
        # Publisher Parts
        #################################

        # For the tour
        self.pub_navigation_state = rospy.Publisher('navigation_state', String, queue_size=1) # ready if not moving, not ready if doing stuff

        self.pub_speech_data = rospy.Publisher('/talk_request', Voice, queue_size=10)

        self.pub_speech_request = rospy.Publisher('/hsrb/mavric/speech_request', Int32, queue_size=10)


        self.pub_robot_head = rospy.Publisher(
            '/hsrb/head_trajectory_controller/command',
            trajectory_msgs.msg.JointTrajectory, queue_size=10)

        # wait to establish connection between the controller
        while self.pub_robot_head.get_num_connections() == 0:
            rospy.sleep(0.1)

        # make sure the controller is running
        rospy.wait_for_service('/hsrb/controller_manager/list_controllers')
        list_controllers = rospy.ServiceProxy(
            '/hsrb/controller_manager/list_controllers',
            controller_manager_msgs.srv.ListControllers)
        running = False
        while running is False:
            rospy.sleep(0.1)
            for c in list_controllers().controller:
                if c.name == 'head_trajectory_controller' and c.state == 'running':
                    running = True

        #idk ... documentation in dev manual: 4.2.3.2.1

        # rospy.init_node('waypoint_navigation_node', anonymous=True)

        # pub = rospy.Publisher('geometry_msgs/Pose2D', PoseStamped, queue_size=10)

        # # wait to establish connection between the controller
        # # move_base and navigation_log_recorder node???
        # while pub.get_num_connections() < 2:
        #     rospy.sleep(0.1)

        # #input goal pose
        # goal_x = 1
        # goal_y = 0
        # goal_yaw = 0

        # # fill ROS message
        # goal = PoseStamped()
        # goal.header.stamp = rospy.Time.now()
        # goal.header.frame_id = "map"
        # goal.pose.position = Point(goal_x, goal_y, 0)
        # quat = tf.transformations.quaternion_from_euler(0, 0, goal_yaw)
        # goal.pose.orientation = Quaternion(*quat)

        # pub.publish(goal)

        #############################################################
        # Subscriber Parts
        #############################################################
        # Set up your subscriber and define its callback
        #example: self.sub_h10_request_state = rospy.Subscriber("/respiration_belt/status", Bool, self.sub_respiration_belt_state_callback)
        #/hsrb/mavric/speech_result
        self.sub_speech_result = rospy.Subscriber("/hsrb/mavric/speech_result", String, self.sub_speech_result_callback)

        #geometry_msgs/Pose2D
        self.sub_pose2D_result = rospy.Subscriber("/hsrb/pose2D", Pose2D, self.sub_pose2D_result_callback) 
        
        self.sub_tour_state = rospy.Subscriber("/tour_state", String, self.sub_tour_state_callback)
        
        
        # initialize ROS publisher
        pub_goal = rospy.Publisher('goal', PoseStamped, queue_size=10)




        #############################################################
        # Service Parts
        #############################################################

        # wait to establish connection between the navigation interface
        # move_base and navigation_log_recorder node
        while pub_goal.get_num_connections() < 2:
            rospy.sleep(0.1)

	    #############################################################
        # ROS main loop
        #############################################################
        r = rospy.Rate(sensor_sampling_rate) # 10hz

        wonse = 0
        # cur_type = "Basic" 
        script_type = "Basic"

        speaking_buffer = 0.08  



        threshold = 0.35  # Adjust threshold as needed

        while not rospy.is_shutdown():
            # Publish the current waypoint
            pub_goal.publish(waypointP[wonse])
            
            if wonse == 0:
                # For the home position: use the odometry reading as the new origin.
                rospy.loginfo("Navigating to Home (wonse 0)")
                # Wait until the robot is near the odometry-reported home
                while not rospy.is_shutdown():
                    current_x, current_y = self.pose2D_result.x, self.pose2D_result.y
                    home_x = waypointG[wonse].target_pose.pose.position.x
                    home_y = waypointG[wonse].target_pose.pose.position.y
                    distance_home = math.dist((current_x, current_y), (home_x, home_y))
                    rospy.loginfo("Distance to Home: %.3f", distance_home)
                    #if distance_home < threshold:
                        # Record the current odometry as the new "home" (rebasing)
                    self.initial_pose = Pose2D(
                        x=self.pose2D_result.x,
                        y=self.pose2D_result.y,
                        theta=self.pose2D_result.theta
                        )
                    rospy.loginfo("New home set: %s", self.initial_pose)
                    break
                    rospy.sleep(0.1)
            
            else:
                # For subsequent waypoints, calculate their positions relative to the new home.
                target_abs_x = waypointG[wonse].target_pose.pose.position.x
                target_abs_y = waypointG[wonse].target_pose.pose.position.y
                target_rel_x = target_abs_x - self.initial_pose.x
                target_rel_y = target_abs_y - self.initial_pose.y

                rospy.loginfo("Navigating to Waypoint %d (relative target: [%.3f, %.3f])",
                            wonse, target_rel_x, target_rel_y)

                # Wait until the relative motion matches the target (i.e. until the robot is near the target waypoint)
                while not rospy.is_shutdown():
                    current_rel_x = self.pose2D_result.x - self.initial_pose.x
                    current_rel_y = self.pose2D_result.y - self.initial_pose.y
                    distance = math.dist((current_rel_x, current_rel_y), (target_rel_x, target_rel_y))
                    rospy.loginfo("Distance to target relative: %.3f", distance)
                    if distance < threshold:
                        break
                    rospy.sleep(0.1)
            
            # Optional: you may want to add a delay or send head movement commands here.
            rospy.loginfo("Waypoint %d reached.", wonse)
            wonse += 1
            if wonse >= len(waypointP):
                rospy.loginfo("Tour ended")
                break

            r.sleep()

        rospy.spin()    # Spin until ctrl + c



    


    def robot_head_move(self, str_typeup_down): #head tilt function takes in a string and returns a trajectory message
        # fill ROS message
        traj = trajectory_msgs.msg.JointTrajectory()
        traj.joint_names = ["head_pan_joint", "head_tilt_joint"]
        p = trajectory_msgs.msg.JointTrajectoryPoint()
        
        if str_typeup_down == "up":
            p.positions = [0.0, 0.5]
        elif str_typeup_down == "mid-up":
            p.positions = [0.0, 0.35]
        elif str_typeup_down == "middle":
            p.positions = [0.0, 0.25]
        else: #this will be "down"
            p.positions = [0.0, 0.0]
        
        p.velocities = [0, 0]
        p.time_from_start = rospy.Duration(3)
        traj.points = [p]
        return traj
    





if __name__ == '__main__':
    rospy.init_node('waypoint_navigation_node', anonymous=True)
    try:
        ic = waypoint_navigation_node()
    except KeyboardInterrupt:
        print("Shutting down")


