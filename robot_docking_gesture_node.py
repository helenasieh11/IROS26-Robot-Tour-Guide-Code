#!/usr/bin/env python3
import rospy
from std_msgs.msg import Int32, String, Bool
import trajectory_msgs.msg
import controller_manager_msgs.srv

def tour_mode_callback(msg):
    rospy.loginfo(f"Received tour mode: {msg.data}")
    # 0: Driving mode
    # 1: Explanation mode

    # Create trajectory message
    traj = trajectory_msgs.msg.JointTrajectory()
    traj.joint_names = ["arm_lift_joint", "arm_flex_joint",
                        "arm_roll_joint", "wrist_flex_joint", "wrist_roll_joint"]
    
    p = trajectory_msgs.msg.JointTrajectoryPoint()
    
    if msg.data == 0:
        # Driving mode
        p.positions = [0.01, 0.0, 0.0, -1.5708, 1.5708]  # Driving mode
    elif msg.data == 1:
        # Explanation mode
        p.positions = [0.01, 0.0, -1.5708, -1.5708, 0.0]  # Explanation mode
    else:
        rospy.logwarn("Unknown tour mode received.")
        return
    
    p.velocities = [0, 0, 0, 0, 0]
    p.time_from_start = rospy.Duration(3)
    traj.points = [p]
    
    # Publish command
    pub.publish(traj)
    rospy.loginfo("Arm trajectory published.")

    rospy.sleep(3.5)  # Ensuring movement completes before sending the ready signal
    arm_ready_pub.publish(True)
    rospy.loginfo("Published 'arm_ready' status")

if __name__ == "__main__":
    rospy.init_node('tour_mode_arm_controller', anonymous=True)
    
    # Initialize publishers
    pub = rospy.Publisher('/hsrb/arm_trajectory_controller/command',
                          trajectory_msgs.msg.JointTrajectory, queue_size=10)
    
    arm_ready_pub = rospy.Publisher('arm_ready', Bool, queue_size=10)

    # Wait for controller
    rospy.wait_for_service('/hsrb/controller_manager/list_controllers')
    list_controllers = rospy.ServiceProxy('/hsrb/controller_manager/list_controllers', 
                                          controller_manager_msgs.srv.ListControllers)

    running = False
    while not running:
        rospy.sleep(0.1)
        for c in list_controllers().controller:
            if c.name == 'arm_trajectory_controller' and c.state == 'running':
                running = True

    rospy.Subscriber('tour_mode', Int32, tour_mode_callback)
    rospy.spin()