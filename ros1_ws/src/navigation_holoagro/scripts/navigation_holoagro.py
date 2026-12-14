#!/usr/bin/env python

import rospy
from unity_robotics_demo_msgs.msg import PosRot
from unity_robotics_demo_msgs.msg import QRPose
from std_msgs.msg import Bool
import time
import sys
import numpy as np
from unitree_sdk2py.core.channel import ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.idl.default import unitree_go_msg_dds__SportModeState_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
from unitree_sdk2py.go2.sport.sport_client import SportClient
from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import ObstaclesAvoidClient

import tf.transformations as tf
import matplotlib.pyplot as plt
from std_msgs.msg import Bool
from geometry_msgs.msg import PointStamped

global x_local_move_init
global y_local_move_init
global theta_local_move_init
x_local_move_init=0
y_local_move_init=0
theta_local_move_init=0


def relative_yaw_to_target(X_g, Y_g, psi, X_target, Y_target):
    delta_x = X_target - X_g 
    delta_y = Y_target - Y_g
    angle_to_target = np.arctan2(delta_y, delta_x)
    relative_yaw = angle_to_target - psi
    relative_yaw = np.arctan2(np.sin(relative_yaw), np.cos(relative_yaw))
    return relative_yaw

def transform_to_global(x_local, y_local, theta_local, X_g, Y_g, psi):
    rotation_matrix = np.array([
        [np.cos(psi), -np.sin(psi)],
        [np.sin(psi),  np.cos(psi)]
    ])
    local_position = np.array([x_local, y_local])
    global_position = rotation_matrix @ local_position + np.array([X_g, Y_g])
    theta_global = theta_local + psi
    return global_position[0], global_position[1], theta_global


class SportModeTest:
    def __init__(self) -> None:


        global x_local_move_init
        global y_local_move_init
        global theta_local_move_init
        # Local movement of the robot (new local position and orientation)
        x_local_move_init = robot_state.position[0]  # Movement in the robot's local x direction
        y_local_move_init = robot_state.position[1]  # Movement in the robot's local y direction
        theta_local_move_init = robot_state.imu_state.rpy[2]  # No additional rotation in this example 
        # Time count
        self.t = 0
        self.dt = 0.01

        # Initial position and yaw
        self.px0 = 0
        self.py0 = 0
        self.yaw0 = 0
        self.xpose_move=0
        self.ypose_move=0
        self.client = ObstaclesAvoidClient()#SportClient()  # Create a sport client
        self.client.SetTimeout(3.0)

        self.client.Init()
        self.client.SwitchSet(True)
        self.init_yaw_achieved = False
        self.straight_goal_reached=False
        time.sleep(2)
        self.client.UseRemoteCommandFromApi(True)
        time.sleep(2)

        # Time count
        self.t = 0
        self.dt = 0.01
        rospy.sleep(self.dt)
        self.move_robot=False
        self.z = 0
        self.x = 0
        self.yaw = 0
        self.qrz = 0
        self.qrx = 0
        self.qr_yaw = 0
        self.x_diff=0
        self.y_diff=0
        self.yaw_diff=0
        self.xref = 0
        self.yref = 0
        self.yawref = 0
        self.run_once = False

        # Data storage for plotting
        self.robot_x = []
        self.robot_y = []
        self.robot_yaw = []
        self.qrcode_x = []
        self.qrcode_y = []
        self.qrcode_yaw = []
        self.person_x = []
        self.person_y = []
        self.person_yaw = []
        self.xdiffvec=[]
        self.ydiffvec=[]
        self.yaw_diffvec=[]
        # Set up the plot
        self.fig, self.axs = plt.subplots(2, 4, figsize=(10, 8))

        self.robot_pos_pub = rospy.Publisher("robot_qr_holo/robot_pos", PointStamped, queue_size=10)
        self.target_pos_pub = rospy.Publisher("robot_qr_holo/target_pos", PointStamped, queue_size=10)

    def GetInitState(self, robot_state: SportModeState_):
        self.px0 = robot_state.position[0]
        self.py0 = -robot_state.position[1]
        self.yaw0 = -robot_state.imu_state.rpy[2]
        
    def pos_person_callback(self, msg):
        self.z = msg.pos_z
        self.x = msg.pos_x
        euler = tf.euler_from_quaternion([-msg.rot_z, msg.rot_x, msg.rot_y, msg.rot_w])
        self.yaw = euler[2]


    def pos_qrcode_callback(self, msg):
        self.qrz = msg.QR_pos_z
        self.qrx = msg.QR_pos_x
        qreuler = tf.euler_from_quaternion([-msg.QR_rot_z, msg.QR_rot_x, msg.QR_rot_y, msg.QR_rot_w])
        self.qr_yaw = -qreuler[1]
            
    def send_robot_callback(self, msg):

        self.move_robot = False

        #if msg.data and not self.run_once:
        #    self.move_robot = True
        #    self.run_once = True
        #if msg.data == False:
        #    self.run_once=False
        if msg.data == True:
            self.move_robot=True

    def MoveToPosition(self, final_x, final_y, final_yaw, duration,robot_state: SportModeState_):

        global x_local_move_init
        global y_local_move_init
        global theta_local_move_init
        ####Added to go to other goals
        if self.move_robot:
            self.init_yaw_achieved = False
            self.straight_goal_reached = False
            #x_local_move_init = robot_state.position[0]  # Movement in the robot's local x direction
            #y_local_move_init = robot_state.position[1]  # Movement in the robot's local y direction
            #theta_local_move_init = robot_state.imu_state.rpy[2]  # No additional rotation in this example
        ####Added to go to other goals

        #if not self.move_robot or self.run_once:
        #    return
        #self.run_once = True
        if not self.move_robot:
            self.client.Move(0.0, 0.0, 0.0)
            return
        print("Executing the Motion")
        #return
        #Position of the robot
        #while True: 
        # Initial robot position and orientation in the global frame HOLOLENS
        X_g = self.qrz #ADDED AS PER REFERENCE FRAME#####################################################
        Y_g = -self.qrx
        psi = -self.qr_yaw  # Initial yaw in radians
        #-self.qr_yaw  # Initial yaw in radians
 
        self.px0 = robot_state.position[0]
        self.py0 = robot_state.position[1]
        self.yaw0 = robot_state.imu_state.rpy[2]
        print(f"QRCODE: x = {X_g:.2f}, y = {Y_g:.2f}")
        # Local movement of the robot (new local position and orientation)
        x_local_move = robot_state.position[0]-x_local_move_init # Movement in the robot's local x direction
        y_local_move = robot_state.position[1]-y_local_move_init  # Movement in the robot's local y direction
        theta_local_move = robot_state.imu_state.rpy[2] - theta_local_move_init  # No additional rotation in this example
        
        # Calculate the new global position and orientation after the local movement
        X_g_new, Y_g_new, psi_new = transform_to_global(x_local_move, y_local_move, theta_local_move, X_g, Y_g, psi)   
        if self.move_robot:
            self.xpose_move=X_g_new
            self.ypose_move=Y_g_new
        print(f"Local Position: x = {self.px0:.2f}, y = {self.py0:.2f}")
        print(f"Local orientation: yaw = {self.yaw0:.2f}")
        print(f"Localdif Position: x = {x_local_move:.2f}, y = {y_local_move:.2f}")
        print(f"Localdif orientation: yaw = {theta_local_move:.2f}")
        print(f"New Global Position: X_g = {X_g_new:.2f}, Y_g = {Y_g_new:.2f}")
        print(f"New Global Orientation (psi): {np.degrees(psi_new):.2f} degrees")
 	
        # Publishing the robot data to ROS
        tmp_point = PointStamped()
        tmp_point.header.stamp = rospy.Time.now()
        tmp_point.point.x = X_g_new
        tmp_point.point.y = Y_g_new
        tmp_point.point.z = np.degrees(psi_new)
        self.robot_pos_pub.publish(tmp_point)    

        # Target position in the global frame
        X_target = final_x# #REMOVED MINUS AS PER REFERENCE FRAME#####################################################
        Y_target = final_y# 
        print("X TARGET " + str(X_target) + " Y TARGET" + str(Y_target))
        
        # Publishing the target data to ROS
        tmp_point.point.x = X_target
        tmp_point.point.y = Y_target
        tmp_point.point.z = 0
        self.target_pos_pub.publish(tmp_point)
        
        # Calculate the relative yaw to the target from the new global position
        relative_yaw = relative_yaw_to_target(X_g_new, Y_g_new, psi_new, X_target, Y_target)

        print(f"Relative Yaw to Target: {np.degrees(relative_yaw):.2f} degrees")
        print(f"qrcode YAW: {np.degrees(psi):.2f} degrees")

        # Calculate required velocities
        velocity_x = 0.6#np.sign(distance_x)*0.1#distance_x / duration
        velocity_y = 0.6#np.sign(distance_y)*0.1#distance_y / duration
        velocity_yaw = np.sign(np.degrees(relative_yaw))*0.4#distance_yaw / duration

        # Calculate the number of iterations
        dt = 0.2  # Time step
        num_iterations = int(duration / dt)

        distance_from_target_g = np.sqrt((X_target - self.xpose_move)**2 + (Y_target - self.ypose_move)**2)
        distance_from_start_pos = np.sqrt((self.xpose_move - X_g_new)**2 + (self.ypose_move - Y_g_new)**2)
        print("d to target:" + str(distance_from_target_g))  
        print("d to target:" + str(distance_from_start_pos))  
        if(abs(np.degrees(relative_yaw))<2.0):
            print("Final Yaw Reached")
            self.init_yaw_achieved = True

        if(abs(distance_from_target_g - distance_from_start_pos) < 0.1 and self.init_yaw_achieved):
            self.straight_goal_reached=True     
            print("Final Goal Reached")
        if(not self.init_yaw_achieved):   
            self.client.Move(0.0,0.0,velocity_yaw)
            time.sleep(dt)
        elif(not self.straight_goal_reached): 
            self.client.Move(velocity_x,0.0,0.0)
            time.sleep(dt)
        else:
            self.client.Move(0.0,0.0,0.0)
            return

# Robot state
robot_state = unitree_go_msg_dds__SportModeState_()
def HighStateHandler(msg: SportModeState_):
    global robot_state
    robot_state = msg

if __name__ == "__main__":
    rospy.init_node('sport_mode_test_node', anonymous=True)
    
    if len(sys.argv) > 1:
        ChannelFactoryInitialize(0, sys.argv[1])
    else:
        ChannelFactoryInitialize(0)
    move_robot = False  # Initialize the move_robot flag
    enable = False
    sub = ChannelSubscriber("rt/sportmodestate", SportModeState_)

    sub.Init(HighStateHandler, 10)
    rospy.sleep(1)

    test = SportModeTest()
    test.GetInitState(robot_state)
    rospy.Subscriber('pos_rot', PosRot, test.pos_person_callback)
    rospy.Subscriber('qr_code_pose', QRPose, test.pos_qrcode_callback)
    rospy.Subscriber('send_robot', Bool, test.send_robot_callback)
    rospy.loginfo("Start test !!!")
    rate = rospy.Rate(1 / test.dt)  # 100 Hz

    while not rospy.is_shutdown():
        test.t += test.dt
        ################################################ 
        test.MoveToPosition(test.z,-test.x,0.0,5.0,robot_state)  #test.MoveToPosition(test.x,test.z,test.yaw,5.0,robot_state)
        #################################################
        time.sleep(test.dt)
        rate.sleep()

    #plt.ioff()  # Turn off interactive mode
    #plt.show()

