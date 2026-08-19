#!/usr/bin/env python3
# Copyright (C) 2016 Toyota Motor Corporation
#rosbag record /hsrb/mavric/speech_result /engagement_detector/value /hsrb/head_rgbd_sensor/rgb/image_raw/compressed /usb_cam/image_raw/compressed
import actionlib
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import Float32MultiArray, Bool, Int32, String, Float32
import trajectory_msgs.msg
import controller_manager_msgs.srv


import rospy
import tf.transformations
import csv
from statistics import mean 
# input goal pose
spot_home = [0.0, 0.0, 0] # Unit: meter meter rad
spot_1 = [1, 0, -1.5708] # Unit: meter meter rad

apc_threhold = 0.5
apc_result = 0.5

sensor_sampling_rate = 10 #unit = milliseconds 

speech = ["Welcome to MAVRIC : Michigan Autonomous Vehicle Research Intergroup Collaboration. MAVRIC is a cross-campus multidisciplinary collaboration to study Autonomous Vehicles at the University of Michigan. MAVRIC represents a truly multidisciplinary approach to studying Autonomous Vehicles.", "test 111", "test 222", "test 333"]


class waypoint_navigation_node():
    #############################################################
    # Subscriber Functions
    #############################################################
    def sub_speech_result_callback(self, msg):
        self.speech_result = msg.data
    def sub_engagement_detector_callback(self, msg): 
        self.engagement_detector_value = msg.data
        if self.engagement_detector_flag:
            self.list_engagement_detector_value.append(self.engagement_detector_value)
            #print(self.list_engagement_detector_value)
        else:
            self.list_engagement_detector_value = []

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
       
        cli = actionlib.SimpleActionClient('/move_base/move', MoveBaseAction)

        # wait for the action server to establish connection
        cli.wait_for_server()

        ## need to clear to mmake pose msgs.
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_home[0], spot_home[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_home[2])
        pose.pose.orientation = Quaternion(*quat)

        goal_0 = MoveBaseGoal()
        goal_0.target_pose = pose

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_1[0], spot_1[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_1[2])
        pose.pose.orientation = Quaternion(*quat)
        
        goal_1 = MoveBaseGoal()
        goal_1.target_pose = pose

        waypoint = [goal_0, goal_1, goal_0]
        print("Here 111")



	    #############################################################
        # ROS main loop
        #############################################################
        r = rospy.Rate(sensor_sampling_rate) # 10hz

        wonse = 0
        speaking_buffer = 0.08  


        while not rospy.is_shutdown():
            print("Here 222")

            
            # need modification  the program with end with out of index
            cli.send_goal(waypoint[wonse])
            # wait for the action server to complete the order
            cli.wait_for_result()
            # print result of navigation
            action_state = cli.get_state()
            if action_state == GoalStatus.SUCCEEDED:
                print("Navigation Succeeded.")           
            # send message to the action server
 
            r.sleep()

        rospy.spin()    # Spin until ctrl + c






if __name__ == '__main__':
    rospy.init_node('waypoint_navigation_node', anonymous=True)
    try:
        ic = waypoint_navigation_node()
    except KeyboardInterrupt:
        print("Shutting down")


