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
spot_home = [0.0, 0.0, 0] # Unit: meter meter rad
spot_base = [0.0.0, 0, 0]
spot_base_final = [0.55, 0, 3.141/2]
spot_start_intro = [1.39, 9.808, 1.840]
spot_base_SAM_lab = [.997, 8.46, 2.073]
spot_SAM_lab = [0.635, 9.200, 0.000]
spot_mavric_lab = [0.703, 0.086, 0.000]
# spot_lab_3 = [1.037, -8.965, 0.000]
# spot_lab_4 = [1.170, -16.541, -0.029]
#spot



sensor_sampling_rate = 10 #unit = milliseconds 

speech = ["Welcome to MAVRIC : Michigan Autonomous Vehicle Research Intergroup Collaboration. MAVRIC is a cross-campus multidisciplinary collaboration to study Autonomous Vehicles at the University of Michigan. MAVRIC represents a truly multidisciplinary approach to studying Autonomous Vehicles.", "test 111", "test 222", "test 333"]

# def pose2d_to_pose_stamped(pose2d):  /###????

class waypoint_navigation_node():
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
        pose.pose.position = Point(spot_base[0], spot_base[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_base[2])
        pose.pose.orientation = Quaternion(*quat)

        goal_1 = MoveBaseGoal()
        goal_1.target_pose = pose

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_start_intro[0], spot_start_intro[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_start_intro[2])
        pose.pose.orientation = Quaternion(*quat)
        
        goal_2 = MoveBaseGoal()
        goal_2.target_pose = pose

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_SAM_lab[0], spot_SAM_lab[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_SAM_lab[2])
        pose.pose.orientation = Quaternion(*quat)
        
        goal_3 = MoveBaseGoal()
        goal_3.target_pose = pose

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_mavric_lab[0], spot_mavric_lab[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_mavric_lab[2])
        pose.pose.orientation = Quaternion(*quat)
        
        goal_4 = MoveBaseGoal()
        goal_4.target_pose = pose

        # pose = PoseStamped()
        # pose.header.stamp = rospy.Time.now()
        # pose.header.frame_id = "map"
        # pose.pose.position = Point(spot_lab_3[0], spot_lab_3[1], 0)
        # quat = tf.transformations.quaternion_from_euler(0, 0, spot_lab_3[2])
        # pose.pose.orientation = Quaternion(*quat)

        # goal_5 = MoveBaseGoal()
        # goal_5.target_pose = pose

        # pose = PoseStamped()
        # pose.header.stamp = rospy.Time.now()
        # pose.header.frame_id = "map"
        # pose.pose.position = Point(spot_lab_3[0], spot_base_final[1], 0)
        # quat = tf.transformations.quaternion_from_euler(0, 0, spot_base_final[2])
        # pose.pose.orientation = Quaternion(*quat)

        # goal_6 = MoveBaseGoal()
        # goal_6.target_pose = pose

        # waypoint = [goal_0, goal_1, goal_2, goal_3, goal_4, goal_5, goal_6, goal_0]
        waypoint = [goal_0, goal_1, goal_2, goal_3, goal_4, goal_0]
        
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
        pub_goal = rospy.Publisher('/goal', PoseStamped, queue_size=10)


        #############################################################
        # Service Parts
        #############################################################


	    #############################################################
        # ROS main loop
        #############################################################
        r = rospy.Rate(sensor_sampling_rate) # 10hz

        wonse = 0
        # cur_type = "Basic" 
        script_type = "Basic"

        speaking_buffer = 0.08  



        while not rospy.is_shutdown():
            #print("waypoint=", wonse, waypoint[wonse])
            #print('current position=', self.pose2D_result)
            
            #script_text = "I will move to new position."
            #self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
            #rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

            #script_text = "Please carefully follow me with keeping safety distance with me."
            #self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
            #rospy.sleep(len(script_text)*speaking_buffer) # unit: sec
            
            ### For Navigation
            # need modification  the program with end with out of index

            cli.send_goal(waypoint[wonse]) 
            
            # script_text = "Robot Moving without sensors!!!."
            # self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
            # rospy.sleep(len(script_text)*speaking_buffer) # unit: sec
            
            # pub_goal.publish(waypoint[wonse])
            
            # current_point = (self.pose2D_result.x, self.pose2D_result.y)
            # goal_point = (waypoint[wonse].target_pose.pose.position.x, waypoint[wonse].target_pose.pose.position.y)
            # distance_goal_current = math.dist(current_point, goal_point) 
            # print("distance_goal_current=", distance_goal_current)

            # while math.dist(current_point, goal_point) > 0.1: ##????
            #     print("not arriveed yet")
            #     current_point = (self.pose2D_result.x , self.pose2D_result.y)

            # print("Goal !!!!!!!!!!!!!!!")
            # wait for the action server to complete the order
            cli.wait_for_result()

            # print result of navigation
            action_state = cli.get_state()
            if action_state == GoalStatus.SUCCEEDED:
                print("Navigation Succeeded." + "waypint= " + str(wonse))

            if wonse == 0: # Home
                print("Go Home (wonse 0)")
                # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures?? 
                self.pub_robot_head.publish(self.robot_head_move("mid-up")) # "up" or "down"
                rospy.sleep(5) # unit sec
              
                wonse += 1

            elif wonse == 1: # Base
                print("Go Base (wonse 1)")
                # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures?? 
                self.pub_robot_head.publish(self.robot_head_move("mid-up")) # "up" or "down"
                rospy.sleep(5) # unit sec
                #print("Enter wonse 1-1")

                # # Introduce script
                # script_text = "Go to Goal 1 1 1 1 1 1 1 1 1"                
                # self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                # rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

                wonse += 1

            
            elif wonse == 2: # Start Intro
                print("Go Start Intro (wonse 2)")
                # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures?? 
                self.pub_robot_head.publish(self.robot_head_move("mid-up"))
                
                
                rospy.sleep(5)
                # cli.send_goal(waypointG[wonse])
                #cli.wait_for_result()  # Wait until the goal is reached or a timeout occurs

                wonse += 1

            elif wonse == 3: # SAM Lab
                print("Go SAM Lab (wonse 3)")
                # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures?? 
                self.pub_robot_head.publish(self.robot_head_move("mid-up"))
                
                #rospy.sleep(5)
                #cli.wait_for_result()  # Wait until the goal is reached or a timeout occurs
                # cli.send_goal(waypointG[wonse])
                

                wonse += 1
            
            elif wonse == 4: # MAVRIC Lab
                print("Go MAVRIC Lab (wonse 4)")
                # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures?? 
                self.pub_robot_head.publish(self.robot_head_move("mid-up"))
                
                #rospy.sleep(5)
                #cli.send_goal(waypointG[wonse])
                #cli.wait_for_result()  # Wait until the goal is reached or a timeout occurs

                wonse += 1

            # elif wonse == 5: # Lab 3
            #     print("Go Lab 3 (wonse 5)")
            #     # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures??
            #     self.pub_robot_head.publish(self.robot_head_move("mid-up"))
                
            #     #rospy.sleep(5)
            #     #cli.send_goal(waypointG[wonse])
            #     #cli.wait_for_result()  # Wait until the goal is reached or a timeout occurs

            #     wonse += 1

            # elif wonse == 5: # Base Final
            #     print("Go Base Final (wonse 5)")
            #     # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures??
            #     self.pub_robot_head.publish(self.robot_head_move("mid-up"))
                
            #     #rospy.sleep(5)
            #     #cli.send_goal(waypointG[wonse])
            #     #cli.wait_for_result()  # Wait until the goal is reached or a timeout occurs

            #     wonse += 1

            elif wonse == 5: # Home
                print("Go Home (wonse 5)")
                # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures??
                self.pub_robot_head.publish(self.robot_head_move("mid-up"))
                
                #rospy.sleep(5)
                #cli.send_goal(waypointG[wonse])
                #cli.wait_for_result()  # Wait until the goal is reached or a timeout occurs

                wonse += 1
                #wonse = 0
            else:

                print("tour ended")
                r.sleep()
                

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
    
    # def robot_arm_move(self, str_type):
    #     # fill ROS message
    #     traj = trajectory_msgs.msg.JointTrajectory()
    #     traj.joint_names = ["arm_lift_joint", "arm_flex_joint", "arm_roll_joint", "wrist_flex_joint", "wrist_roll_joint"]
    #     p = trajectory_msgs.msg.JointTrajectoryPoint()
        
    #     if str_type == "up":
    #         p.positions = [0.5, 0.5, 0.0, 0.0, 0.0]
    #     elif str_type == "middle":
    #         p.positions = [0.25, 0.25, 0.0, 0.0, 0.0]
    #     else:
    #         p.positions = [0.0, 0.0, 0.0, 0.0, 0.0]
    #     p.velocities = [0, 0, 0, 0, 0]
    #     p.time_from_start = rospy.Duration(3)
    #     traj.points = [p]
    #     return traj




if __name__ == '__main__':
    rospy.init_node('waypoint_navigation_node', anonymous=True)
    try:
        ic = waypoint_navigation_node()
    except KeyboardInterrupt:
        print("Shutting down")


