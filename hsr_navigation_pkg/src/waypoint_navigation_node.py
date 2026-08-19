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

from tmc_msgs.msg import Voice

import rospy
import tf.transformations
import csv
from statistics import mean 
# input goal pose
spot_home = [0.0, 0.0, 0] # Unit: meter meter rad
spot_1 = [-0.05, 1.86, -1.5708] # Unit: meter meter rad
spot_2 = [-0.68, -0.58, 0] # Unit: meter meter rad
spot_3 = [0.48, -1.04, 1.5708] # Unit: meter meter rad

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

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_2[0], spot_2[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_2[2])
        pose.pose.orientation = Quaternion(*quat)
        
        goal_2 = MoveBaseGoal()
        goal_2.target_pose = pose


        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_3[0], spot_3[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_3[2])
        pose.pose.orientation = Quaternion(*quat)
        
        goal_3 = MoveBaseGoal()
        goal_3.target_pose = pose


        waypoint = [goal_0, goal_1, goal_2, goal_3, goal_0]
        
        
        speech_msg = Voice()
        speech_msg.language = 1


        #############################################################
        # Publisher Parts
        #################################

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

        self.sub_engagement_detector = rospy.Subscriber("/engagement_detector/value", Float32, self.sub_engagement_detector_callback)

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
            script_text = "I will move to new position."
            self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
            rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

            script_text = "Please carefully follow me with keeping safety distance with me."
            self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
            rospy.sleep(len(script_text)*speaking_buffer) # unit: sec
            
            # need modification  the program with end with out of index
            cli.send_goal(waypoint[wonse])
            # wait for the action server to complete the order
            cli.wait_for_result()
            # print result of navigation
            action_state = cli.get_state()
            if action_state == GoalStatus.SUCCEEDED:
                print("Navigation Succeeded.")           
            # send message to the action server
            scripts = {
                'Basic': '',
                'Advanced': '',
                'Application': ''
            }             
            if wonse == 0:
                # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures?? 
                self.pub_robot_head.publish(self.robot_head_move("up")) # "up" or "down"
                rospy.sleep(5) # unit sec

                # Introduce script
                script_text = "Welcome to MAVRIC : Michigan Autonomous Vehicle Research Intergroup Collaboration."                
                self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

                script_text = "MAVRIC is a cross-campus multidisciplinary collaboration to study Autonomous Vehicles at the University of Michigan."                
                self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

                script_text = "MAVRIC represents a truly multidisciplinary approach to studying Autonomous Vehicles."                
                self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

                script_text = "Do you want to choose the short tour? Please say yes or no after beep sound."
                self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

                script_text = "BEEP"
                self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

                self.pub_speech_request.publish(Int32(data = 1)) ## reqest to start speech recongition
                rospy.sleep(10) 
                if 'yes' in self.speech_result:
                    self.visitor_preference = 0.3 # x1
                    script_text = "Your selection is short tour."
                elif 'no' in self.speech_result:
                    self.visitor_preference = 0.7 # x1
                    script_text = "Your selection is long tour."
                else:
                    self.visitor_preference = 0.5
                    script_text = "Sorry, we did not recognize your choice. We will start with the short tour"
                    
                self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                rospy.sleep(len(script_text)*speaking_buffer) # unit sec

              
                script_text = "Please carfully follow me with keeping safety distance with me."
                self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

                wonse += 1

            elif wonse < 4 and wonse > 0:
                # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures?? 
                self.pub_robot_head.publish(self.robot_head_move("up")) # "up" or "down"
                rospy.sleep(5) # unit sec


                file_path = '/home/mavric-hsr/catkin_ws_hsr/src/hsr_tts_test/spot_' + str(wonse) + '.csv'
                # read the csv file    
                with open(file_path, mode='r') as csvfile:
                    csv_reader = csv.reader(csvfile)
                    headers = next(csv_reader)  # Skip the header row
                    for row in csv_reader:
                        script_type = row[0]
                        content = ' '.join(row[1:])  # Combine the split content parts
                        if script_type in scripts:
                            scripts[script_type] += content + ' '  # Append content to the respective script type       
                
                ###################################### From Here
                # Basic script
                self.engagement_detector_flag = True # to start to save enagement values (making array)
                script_type = "Basic"
                text = scripts[script_type]
                self.pub_speech_data.publish(Voice(language=1, sentence=text))
                rospy.sleep(len(text) * speaking_buffer) 

                mean_engagement = mean(self.list_engagement_detector_value) # for APC algorithm, it uses only mean of engagement values
                self.engagement_detector_flag = False # to stop to save enagement values                
                apc_result = self.adpative_content_planner(mean_engagement, self.visitor_preference) # calculate the APC result // need to find optimal weight value for preference and engagement value.
                print(wonse, mean_engagement, self.visitor_preference, apc_result)             

                self.list_engagement_detector_value = [] # clear engagment list

                # Advanced script
                ## APC algorthm here.
                if apc_result <= apc_threhold: # based on apc_result, robot decides the next action.
                    script_text = "Do you want to continue with advanced script? Please say yes or no after beep sound."
                    self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                    rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

                    script_text = "BEEP"
                    self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                    rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

                    self.pub_speech_request.publish(Int32(data = 1)) ## reqest to start speech recongition
                    rospy.sleep(10) 
                    if 'yes' in self.speech_result:
                        script_text = "We will continue with advanced script."
                        script_type = "Advanced"
                    elif 'no' in self.speech_result:
                        script_text = "We will not continue with advanced script."
                    else:
                        script_text = "Sorry, we did not recognize your choice. We will continue with advanced script."
                        script_type = "Advanced"
                    
                    self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                    rospy.sleep(len(script_text)*speaking_buffer) # unit sec
                    # print(self.speech_result, self.visitor_preference) # debug  
                else:
                    script_type = "Advanced"   

                # Execute the advanced script
                if script_type == "Advanced":               
                    # text_type = "This is " + script_type + " introduction."
                    # self.pub_speech_data.publish(Voice(language=1, sentence=text_type))
                    # rospy.sleep(len(text_type) * 0.03) 
                    self.engagement_detector_flag = True

                    text = scripts[script_type]
                    self.pub_speech_data.publish(Voice(language=1, sentence=text))
                    rospy.sleep(len(text) * speaking_buffer)  
                    
                    
                    mean_engagement = mean(self.list_engagement_detector_value) # for APC algorithm, it uses only mean of engagement values
                    self.engagement_detector_flag = False
                    apc_result = self.adpative_content_planner(mean_engagement, self.visitor_preference)
                    print(wonse, mean_engagement, self.visitor_preference, apc_result)             
                    self.list_engagement_detector_value = []
                # if not continue with advanced script, robot won't ask application script
                else:
                    wonse += 1
                    r.sleep()
                    continue      

                  
                if apc_result <= apc_threhold:
                    # Application script
                    script_text = "Do you want to continue with application script? Please say yes or no after beep sound."
                    self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                    rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

                    script_text = "BEEP"
                    self.pub_speech_data.publish(Voice(language=1, sentence=script_text))

                    self.pub_speech_request.publish(Int32(data = 1)) ## reqest to start speech recongition
                    rospy.sleep(10) 
        
                    if 'yes' in self.speech_result:
                        script_text = "We will continue with application script."
                        script_type = "Application"
                    elif 'no' in self.speech_result:
                        script_text = "We will not continue with application script."
                    else:
                        script_text = "Sorry, we did not recognize your choice. We will continue with application script."
                        script_type = "Application"
                        
                    self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                    rospy.sleep(len(script_text)*speaking_buffer) # unit sec
                    # print(self.speech_result, self.visitor_preference) # debug  
                else:
                    script_type = "Application"

                # Execute the application script
                if script_type == "Application":               
                    # text_type = "This is " + script_type + " introduction."
                    # self.pub_speech_data.publish(Voice(language=1, sentence=text_type))
                    # rospy.sleep(len(text_type) * 0.03) 
                    
                    self.engagement_detector_flag = True
                    text = scripts[script_type]
                    self.pub_speech_data.publish(Voice(language=1, sentence=text))
                    rospy.sleep(len(text) * speaking_buffer)   

                    mean_engagement = mean(self.list_engagement_detector_value) # for APC algorithm, it uses only mean of engagement values
                    self.engagement_detector_flag = False
                    apc_result = self.adpative_content_planner(mean_engagement, self.visitor_preference)
                    self.list_engagement_detector_value = []
                    print(wonse, mean_engagement, self.visitor_preference, apc_result)             

                wonse += 1
            elif wonse == 4:
                # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures?? 
                self.pub_robot_head.publish(self.robot_head_move("up")) # "up" or "down"
                rospy.sleep(5) # unit sec                        
                # End script
                script_text = "This is the end of the tour. Thank you for visiting."
                self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
                rospy.sleep(len(script_text)*speaking_buffer) # unit sec
                wonse += 1
            else:
                print("tour ended")
                

            r.sleep()

        rospy.spin()    # Spin until ctrl + c



    def adpative_content_planner (self, mean_engagement, preference):
        
        w_preference = 0.6
        w_engagement = 0.4
        # linear threshold algorithm 
        overall_apc_result = preference*w_preference + mean_engagement*w_engagement

        #print(mean_engagement, preference, overall_apc_result)

        return overall_apc_result



    def robot_head_move(self, str_typeup_down):
        # fill ROS message
        traj = trajectory_msgs.msg.JointTrajectory()
        traj.joint_names = ["head_pan_joint", "head_tilt_joint"]
        p = trajectory_msgs.msg.JointTrajectoryPoint()
        
        if str_typeup_down == "up":
            p.positions = [0.0, 0.5]
        else:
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


