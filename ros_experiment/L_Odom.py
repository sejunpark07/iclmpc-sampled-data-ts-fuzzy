#! /usr/bin/env python
import matplotlib.pyplot as plt
import rospy
import numpy as np
# from nav_msgs.msg import Odometry
from nav_msgs.msg import Odometry
from matplotlib.animation import FuncAnimation
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import MarkerArray


class Visualiser:
    def __init__(self):
        self.fig, self.ax = plt.subplots()
        self.ln_odom1, = plt.plot([], [], 'ro', markersize = 1)
        self.ln_odom2, = plt.plot([], [], 'bo', markersize = 1)
        self.ln_global_path, = plt.plot([], [], 'go', markersize = 1)

        self.x_data1, self.y_data1 = [], []
        self.x_data2, self.y_data2 = [], []
        self.global_waypoints_x, self.global_waypoints_y = [], [] 

        self.ax.grid(True)
    def plot_init(self):
        self.ax.set_xlim(-0.5, 0.5)
        self.ax.set_ylim(-0.5, 1)
        return self.ln_odom1, self.ln_odom2, self.ln_global_path  

    # def path_callback(self, path_msg):
    #     global_waypoints = path_msg.markers[0].points
    #     for i in range(len(global_waypoints)):
    #         self.global_waypoints_x.append(global_waypoints[i].x)
    #         self.global_waypoints_y.append(global_waypoints[i].y)

    def odom_callback1(self, msg):
        self.x_data1.append(msg.pose.pose.position.x + 0.3)
        self.y_data1.append(msg.pose.pose.position.y)
        
    def odom_callback2(self, msg):    
        self.x_data2.append(msg.pose.pose.position.x)
        self.y_data2.append(msg.pose.pose.position.y)

    def update_plot(self, frame):
        self.ln_odom1.set_data(self.x_data1, self.y_data1)
        self.ln_odom2.set_data(self.x_data2, self.y_data2)
        
        # self.ln_odom.global_path(self.global_waypoints_x, self.global_waypoints_y)
        return self.ln_odom1, self.ln_odom2, self.ln_global_path


rospy.init_node('LIO_plot_node')
vis = Visualiser()
sub = rospy.Subscriber('/odom', Odometry, vis.odom_callback1)
sub = rospy.Subscriber('/turtlebot2/odom', Odometry, vis.odom_callback2)
# sub = rospy.Subscriber('/global_waypoints_rviz', MarkerArray, vis.path_callback)

ani = FuncAnimation(vis.fig, vis.update_plot, init_func=vis.plot_init)
plt.show(block=True) 

# import rospy