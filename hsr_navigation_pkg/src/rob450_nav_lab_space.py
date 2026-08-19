#!/usr/bin/env python3
# Copyright (C) 2016 Toyota Motor Corporation
#rosbag record /hsrb/mavric/speech_result /engagement_detector/value /hsrb/head_rgbd_sensor/rgb/image_raw/compressed /usb_cam/image_raw/compressed
import actionlib
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Quaternion, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import Float32MultiArray, Bool, Int32, String, Float32, Int32MultiArray
import trajectory_msgs.msg
import controller_manager_msgs.srv
import subprocess

from tmc_msgs.msg import Voice

import rospy
import tf.transformations
import csv
from statistics import mean 
import tf
from geometry_msgs.msg import PoseWithCovarianceStamped

# input goal pose
# input goal pose

'''
LAB SPACE
Start/End Position:
x: 0.0
y: 0.0
theta: 0.0

Poster 1:
x: 0.14844756091160338
y: -0.8368177681946042
theta: -3.139614360164469

Poster 2:
x: -0.3295964969225341
y: 1.0463362993105354
theta: -1.6784182290070209
'''

## Poster Locations [x,y,z, ox,oy,oz,ow]
spot_home       = [0.00, 0.00, 0.00, 0.0, 0.0, 0.0, 1.0] # Unit: meter meter rad 
spot_base      = [1.1665340886807063, -0.05710576347658404, 1.528667926737528]
spot_show      = [1.1062012011855273, 1.3262757661734514, 2.550811534828322] # Unit: meter meter rad
spot_trial      = [-0.28691355065320423, 2.0454868723529467, 1.5711839117297854] # Unit: meter meter rad
spot_intro      = [1.2307200814129302, -1.8146480811489945, 1.4639685335021813] # Unit: meter meter rad
spot_start      = [1.126188214080907, -3.3083110409254806, -1.5996166500779156] # Unit: meter meter rad
spot_center      = [3.8833513182391814, -6.186598166438303, 3.008649777005508] # Unit: meter meter rad

## Poster Locations
#spot_poster_1 = [-2.6723132244914094, 1.0553693860398108, 2.7718565641116935] #2d_pose
spot_poster_1 = [-2.9892871129262346, -0.25875876637538653, 2.7718565641116935] #2d_pose
#

spot_poster_2 = [-0.37084390448753124, -3.641209773476305, -0.595614595714824]
spot_poster_3 = [4.594729320022416, -9.27328564832024, 1.574915619539467]

spot_poster_4 = [7.12538912130994, -9.36413892102662, 2.281742595561658]
spot_poster_5 = [-0.30541206870833754, -4.815093679190658, -0.1943942335514099]
spot_poster_6 = [8.298469520418099, -3.2434564319879677, -2.561568975237083]

spot_poster_7 = [0.5494595474557186, -9.46675180578912, 0.914072577508206]
spot_poster_8 = [4.046516724850031, -3.733515834362468, -1.567125801552351]
spot_poster_9 = [3.1302758820167247, -9.304792736600858, 1.656436144480287]


sensor_sampling_rate = 10 #unit = milliseconds 

speech = ["Welcome to MAVRIC : Michigan Autonomous Vehicle Research Intergroup Collaboration. MAVRIC is a cross-campus multidisciplinary collaboration to study Autonomous Vehicles at the University of Michigan. MAVRIC represents a truly multidisciplinary approach to studying Autonomous Vehicles.", "test 111", "test 222", "test 333"]

btn_status = True #False

def sub_hsr_btn_callback(data):
    global btn_status    
    if data.data:
        print("Button Pressed")
        btn_status = True


# function that kills nodes
def kill_ros_nodes(node_name):
    try:
        # Get the list of currently running nodes
        result = subprocess.run(['rosnode', 'list'], stdout=subprocess.PIPE, check=True, text=True)
        running_nodes = result.stdout.splitlines()
        if node_name in running_nodes:
            subprocess.run(['rosnode', 'kill', node_name], check=True)
            print(f"Node {node_name} killed Successfully.")
        else:
            print(f"Node {node_name} not running, skipping kill.")
    except subprocess.CalledProcessError as e:
        print(f"Failed to kill node {node_name}: {e}")


class waypoint_navigation_node():
    #############################################################
    # Subscriber Functions
    #############################################################

    def sub_speech_result_callback(self, msg):
        self.speech_result = msg.data
    
    def sub_docking_status_callback(self, msg):
        self.docking_status = msg.data

    #############################################################
    # Main Loop
    #############################################################
    def __init__(self):
        print("33333333333333")
        ### Publisher
        pub_twist_robot = rospy.Publisher('/hsrb/command_velocity', Twist, queue_size=10)
        

        #############################################################
        # Global Variables
        #############################################################
        #example: self.dx_1_read_position_data = 0
        # fill ROS message
        # initialize action client
        self.docking_status = 0
        self.speech_result = ''
        self.engagement_detector_flag = False
       
        cli = actionlib.SimpleActionClient('/move_base/move', MoveBaseAction)

        # wait for the action server to establish connection
        cli.wait_for_server()

        ## need to clear to mmake pose msgs.

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_show[0], spot_show[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_show[2])
        pose.pose.orientation = Quaternion(*quat)
        goal_spot_show = MoveBaseGoal()
        goal_spot_show.target_pose = pose


        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_trial[0], spot_trial[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_trial[2])
        pose.pose.orientation = Quaternion(*quat)
        goal_spot_trial = MoveBaseGoal()
        goal_spot_trial.target_pose = pose


        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_home[0], spot_home[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_home[2])
        pose.pose.orientation = Quaternion(*quat)
        goal_spot_home = MoveBaseGoal()
        goal_spot_home.target_pose = pose

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_base[0], spot_base[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_base[2])
        pose.pose.orientation = Quaternion(*quat)
        goal_spot_base = MoveBaseGoal()
        goal_spot_base.target_pose = pose


        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_intro[0], spot_intro[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_intro[2])
        pose.pose.orientation = Quaternion(*quat)
        goal_spot_intro  = MoveBaseGoal()
        goal_spot_intro .target_pose = pose


        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_start[0], spot_start[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_start[2])
        pose.pose.orientation = Quaternion(*quat)
        
        goal_spot_start = MoveBaseGoal()
        goal_spot_start.target_pose = pose

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_poster_1[0], spot_poster_1[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_poster_1[2])
        pose.pose.orientation = Quaternion(*quat)        
        goal_poster_1 = MoveBaseGoal()
        goal_poster_1.target_pose = pose


        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_poster_2[0], spot_poster_2[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_poster_2[2])
        pose.pose.orientation = Quaternion(*quat)        
        goal_poster_2 = MoveBaseGoal()
        goal_poster_2.target_pose = pose

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_poster_3[0], spot_poster_3[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_poster_3[2])
        pose.pose.orientation = Quaternion(*quat)        
        goal_poster_3 = MoveBaseGoal()
        goal_poster_3.target_pose = pose

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_center[0], spot_center[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_center[2])
        pose.pose.orientation = Quaternion(*quat)        
        goal_center = MoveBaseGoal()
        goal_center.target_pose = pose

        pose = PoseStamped()    
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"    
        pose.pose.position = Point(spot_poster_4[0], spot_poster_4[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_poster_4[2])
        pose.pose.orientation = Quaternion(*quat)        
        goal_poster_4 = MoveBaseGoal()
        goal_poster_4.target_pose = pose                    

        pose = PoseStamped()    
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_poster_5[0], spot_poster_5[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_poster_5[2])
        pose.pose.orientation = Quaternion(*quat)
        goal_poster_5 = MoveBaseGoal()
        goal_poster_5.target_pose = pose

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_poster_6[0], spot_poster_6[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_poster_6[2])
        pose.pose.orientation = Quaternion(*quat)
        goal_poster_6 = MoveBaseGoal()
        goal_poster_6.target_pose = pose
        
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_poster_7[0], spot_poster_7[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_poster_7[2])
        pose.pose.orientation = Quaternion(*quat)
        goal_poster_7 = MoveBaseGoal()
        goal_poster_7.target_pose = pose

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_poster_8[0], spot_poster_8[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_poster_8[2])
        pose.pose.orientation = Quaternion(*quat)
        goal_poster_8 = MoveBaseGoal()
        goal_poster_8.target_pose = pose
        
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position = Point(spot_poster_9[0], spot_poster_9[1], 0)
        quat = tf.transformations.quaternion_from_euler(0, 0, spot_poster_9[2])
        pose.pose.orientation = Quaternion(*quat)
        goal_poster_9 = MoveBaseGoal()
        goal_poster_9.target_pose = pose
        #############################################################
        


        speech_msg = Voice()
        speech_msg.language = 1 

        print("444444444444")

        #############################################################
        # Publisher Parts
        #################################
        self.pub_docking_start = rospy.Publisher("/robot_tour/docking_start", Int32MultiArray, queue_size=10)

        self.pub_speech_data = rospy.Publisher('/talk_request', Voice, queue_size=10)
        self.pub_speech_request = rospy.Publisher('/hsrb/mavric/speech_request', Int32, queue_size=10)


        self.pub_robot_head = rospy.Publisher(
            '/hsrb/head_trajectory_controller/command',
            trajectory_msgs.msg.JointTrajectory, queue_size=10)
        # wait to establish connection between the controller
        while self.pub_robot_head.get_num_connections() == 0:
            rospy.sleep(0.1)
        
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
        
        running = False
        gripper_running = False
        arm_running = False

        while running is False:
            rospy.sleep(0.1)
            for c in list_controllers().controller:
                if c.name == 'head_trajectory_controller' and c.state == 'running':
                    running = True
                if c.name == 'gripper_controller' and c.state == 'running':
                    gripper_running = True
                if c.name == 'arm_trajectory_controller' and c.state == 'running':
                    arm_running = True

        self.arm_traj = trajectory_msgs.msg.JointTrajectory()
        self.arm_traj.joint_names = ["arm_lift_joint", "arm_flex_joint",
                                "arm_roll_joint", "wrist_flex_joint", "wrist_roll_joint"]
        self.arm_p = trajectory_msgs.msg.JointTrajectoryPoint()
      
        self.gripper_traj = trajectory_msgs.msg.JointTrajectory()
        self.gripper_traj.joint_names = ["hand_motor_joint"]
        self.gripper_p = trajectory_msgs.msg.JointTrajectoryPoint()

        #############################################################
        # Subscriber Parts
        #############################################################
        # Set up your subscriber and define its callback
        #example: self.sub_h10_request_state = rospy.Subscriber("/respiration_belt/status", Bool, self.sub_respiration_belt_state_callback)
        #/hsrb/mavric/speech_result
        self.sub_speech_result = rospy.Subscriber("/hsrb/mavric/speech_result", String, self.sub_speech_result_callback)
        rospy.Subscriber('/hsrb/switch_input', Bool, sub_hsr_btn_callback) # Subscribe to your topic
        self.sub_docking_status = rospy.Subscriber("/robot_tour/docking_status", Int32, self.sub_docking_status_callback)

        

        
        #############################################################
        # Service Parts
        #############################################################


	    #############################################################
        # ROS main loop
        #############################################################
        r = rospy.Rate(sensor_sampling_rate) # 10hz

        wonse = 0

        waypoint = [
                    # trial navigation
                    goal_spot_home, #goal_spot_base, goal_spot_show, goal_spot_trial,
                    # goal_poster_1 
                    # start actual navigation
                    # goal_spot_intro, goal_spot_start, goal_center, 

                    # poster waypoints
                    goal_poster_1, #goal_poster_2, goal_poster_3, goal_center
                    # goal_poster_4, goal_poster_5, goal_poster_6, goal_center,
                    # goal_poster_7, goal_poster_8, goal_poster_9, goal_center,

                    goal_spot_home
                    ]
                    

        print("33333333333333")

        while not rospy.is_shutdown():
            #script_text = "I will move to new position."
            #self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
            #rospy.sleep(len(script_text)*speaking_buffer) # unit: sec

            #script_text = "Please carefully follow me with keeping safety distance with me."
            #self.pub_speech_data.publish(Voice(language=1, sentence=script_text))
            #rospy.sleep(len(script_text)*speaking_buffer) # unit: sec
            
            ### For Navigation
            
            if btn_status == False:
                print("Waiting for the button to be pressed...")
                r.sleep()
                continue  # Skip the rest of the loop if button is not pressed      '
            
            else: 
                print("Button pressed, starting navigation...")                     

                if wonse == 0:
                    rospy.sleep(5) ## need to speak
                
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
    
                print("Arm trajectory published.")




                if wonse > len(waypoint):
                    print("All waypoints have been visited. Exiting navigation loop.")  
                    return # Exit the loop if all waypoints have been visited
                
                else:
                    print("waypoint: ", wonse),
                    # CHANGED ROBOT HEAD  --> need to add delay --> (+) arm gestures?? 
                    self.pub_robot_head.publish(self.robot_head_move("up")) # "up" or "down"
                    rospy.sleep(5) # unit sec
                
                    # need modification  the program with end with out of index
                    cli.send_goal(waypoint[wonse]) # does this make it move?
                    # wait for the action server to complete the order
                    cli.wait_for_result()
                    # print result of navigation

                    self.pub_robot_head.publish(self.robot_head_move("down")) # "up" or "down"
                    action_state = cli.get_state()
                    if action_state == GoalStatus.SUCCEEDED:
                        print("Navigation Succeeded." + "waypint= " + str(wonse))

                    print("Arrival:", wonse)
                    rospy.sleep(3)

                    # Need to send docking_start:
                    if wonse in [1]:
                        self.pub_docking_start.publish(Int32MultiArray(data = [1, int((wonse)*10)]))

                        while self.docking_status != 2 and not rospy.is_shutdown():
                            print("Waiting for docking to start...")
                            r.sleep()



                    #rostopic pub /avatar_state std_msgs/Int32 "data: 1" 

                    # Initialize laser location to current robot pose
                    try:
                        # Get current robot pose from tf
                        listener = tf.TransformListener()
                        listener.waitForTransform("map", "base_link", rospy.Time(0), rospy.Duration(3.0))
                        (trans, rot) = listener.lookupTransform("map", "base_link", rospy.Time(0))
                        pose_msg = PoseWithCovarianceStamped()
                        pose_msg.header.stamp = rospy.Time.now()
                        pose_msg.header.frame_id = "map"
                        pose_msg.pose.pose.position.x = trans[0]
                        pose_msg.pose.pose.position.y = trans[1]
                        pose_msg.pose.pose.position.z = trans[2]
                        pose_msg.pose.pose.orientation.x = rot[0]
                        pose_msg.pose.pose.orientation.y = rot[1]
                        pose_msg.pose.pose.orientation.z = rot[2]
                        pose_msg.pose.pose.orientation.w = rot[3]
                        pose_msg.pose.covariance = [0.0]*36
                        pub_laser_pose = rospy.Publisher('/laser_2d_correct_pose', PoseWithCovarianceStamped, queue_size=1, latch=True)
                        # Wait for publisher connection
                        rospy.sleep(0.5)
                        pub_laser_pose.publish(pose_msg)
                        print("Published current pose to /laser_2d_correct_pose")
                    except Exception as e:
                        print("Failed to publish current pose to /laser_2d_correct_pose:", e)
                        
                        
                        '''
                        rostopic pub /laser_2d_correct_pose geometry_msgs/PoseWithCovarianceStamped "header:
                            frame_id: 'map'
                            pose:
                            pose:
                            position: {x: 0.0,    y: 0.0,  z: 0.0}
                            orientation: {x: 0.0, y: 0.0, z: 0, w:  1}
                            covariance: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                            0.0, 0.0, 0.0, 0.0, 0.0, 0.0]" --once
                        '''
                    # delay 
                    rospy.sleep(5)
                    wonse+=1


            r.sleep()

        rospy.spin()    # Spin until ctrl + c



    


    def robot_head_move(self, str_typeup_down):
        # fill ROS message
        traj = trajectory_msgs.msg.JointTrajectory()
        traj.joint_names = ["head_pan_joint", "head_tilt_joint"]
        p = trajectory_msgs.msg.JointTrajectoryPoint()
        
        if str_typeup_down == "up":
            p.positions = [0.0, 0.35]      
        else: #this will be "down"
            p.positions = [0.0, 0.0]

        p.velocities = [0, 0]
        p.time_from_start = rospy.Duration(3)
        traj.points = [p]
        return traj
    
 

if __name__ == '__main__':

    # kill head following robot moving direction node
    kill_ros_nodes('/viewpoint_controller')

    print("11111111111")

    rospy.init_node('waypoint_navigation_node', anonymous=True)
    print("222222222222")
    try:
        ic = waypoint_navigation_node()
    except KeyboardInterrupt:
        print("Shutting down")


