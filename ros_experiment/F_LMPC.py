import rospy
from geometry_msgs.msg import Twist, PoseStamped, Pose2D
from tf.transformations import euler_from_quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import Time
from std_msgs.msg import Float64
import numpy as np
import csv
import math
import matplotlib.pyplot as plt


# csv_file = 'Follow_data.csv'

# with open(csv_file, 'w', newline='') as file:
    
#     writer =csv.writer(file)
    
#     writer.writerow('X', 'Y', 'Theta')
alpha_true = np.loadtxt('parameter_real.csv', delimiter=',')
global follow_x
global follow_y
global follow_heading
global leader_x, leader_y, leader_heading
global error_state, k
twist = Twist()
pose = Pose2D()
leader_x = 0.0
leader_y = 0.0
leader_heading = 0.0
follow_x, follow_y = 0.0, 0.0
follow_heading = 0.0
i = 0
j = 0
k = 0
error_state = np.zeros((3,10000))

vr = 0
wr = 0
ti = 0.1
# disired_distance = 1.0
leader_data_buffer = []
rospy.init_node('robot_data_check')
tf = 20
ti = 0.01
tspan = np.arange(0, tf, ti)

sample_size = len(tspan)

Follower = np.zeros((3, sample_size))
Follower[:,0] = np.array([0, 0, 0])

def odom_callback(msg):
    global follow_x, follow_y
    follow_x = msg.pose.pose.position.x
    follow_y = msg.pose.pose.position.y
    
    orientation = msg.pose.pose.orientation
    (roll, pitch, follow_heading) = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])
    
    follow_heading = msg.pose.pose.orientation.w
    
    rospy.loginfo("Follow Position:  x={}, y={}, theta={}".format(follow_x, follow_y, follow_heading))
    
    # with open(csv_file, 'a', newline='') as file:
    #     writer = csv.writer(file)
    #     writer.writerow([follow_x, follow_y, follow_heading])
    
def Velocity_callback(Velocity):
    
    #rospy.loginfo("Receive Linear and Angular : linear={}, angular={}".format(Velocity.linear.x, Velocity.angular.z))
    global vr, wr
    # distance_error = data.linear.x - disired_distance
    # vr = data.linear.x * distance_error
    vr = Velocity.linear.x
    wr = Velocity.angular.z
    leader_data_buffer.append((vr, wr))

def leader_data(msg):
    global leader_x, leader_y, leader_heading, error_state
    leader_x = msg.x
    leader_y = msg.y
    leader_heading = msg.theta
    x_e = leader_x-follow_x
    y_e = leader_y-follow_y
    theta_e = leader_heading-follow_heading
    #rospy.loginfo("Leader x = {}, y = {}, theta = {}".format(leader_x, leader_y, leader_heading))
    #k = k+1
    error_state = np.array([leader_x-follow_x,leader_y-follow_y,leader_heading-follow_heading])


    #return leader_x, leader_y, leader_heading
    #rospy.loginfo("error_state: {}".format(error_state))
    

rospy.Subscriber("leader_info", Pose2D, leader_data)    
Velocity_sub = rospy.Subscriber("Velcity_Data", Twist, Velocity_callback)
cmd_pub = rospy.Publisher("/turtlebot2/cmd_vel", Twist, queue_size = 1)
Velocity_pub = rospy.Publisher("Velocity_Data", Twist, queue_size = 10)
Position_pub = rospy.Publisher("Position_Data", PoseStamped, queue_size = 10)
Odometry_pub = rospy.Publisher("Odom_Data", Odometry, queue_size = 10)


leader_heading = leader_heading
follow_heading = follow_heading

distance_to_leader = math.sqrt((leader_x - follow_x)**2 + (leader_y - follow_y)**2)
desired_distance = 0.5

error_distance = desired_distance - distance_to_leader

desired_heading = math.atan2(leader_y - follow_y, leader_x - follow_x)
error_heading = desired_heading - follow_heading

Kp_distance = 1.0
linear_velocity = Kp_distance * error_distance

Kp_heading = 1.0
angular_velocity = Kp_heading * error_heading

rospy.Subscriber("/turtlebot2/odom", Odometry, odom_callback)

rate = rospy.Rate(10)


Velocity = Twist()
Position = PoseStamped()



start_time = rospy.get_time()
#rospy.loginfo("State time: {}".format(start_time))
fixed_velocity_duration = rospy.Duration(2)
# 시간대 및 데이터 저장을 위한 리스트 생성
time_data = []
linear_velocity_data = []
angular_velocity_data = []

while not rospy.is_shutdown():

    #leader_data

    rospy.loginfo("Leader1111 x = {}, y = {}, theta = {}".format(leader_x, leader_y, leader_heading))
    #rospy.loginfo("Leader Position: x={}, y={}, theta={}".format(e1, e2, e3))
    #rospy.loginfo("Follow Position: x={}, y={}, theta={}".format(follow_x, follow_y, follow_heading))
    
    vr_true = 0.7 + (0.5 * np.sin(2 * np.pi * (ti * i + 2) / 6 + 1) + 0.5 * np.cos(
            4 * np.pi * (ti * i + 2) / 6) + 1) * 1 / np.sqrt((ti * i + 2) + 1)
    wr_true = 0.7 - (0.5 * np.sin(2 * np.pi * (ti * i + 2) / 6 + 1) + 0.5 * np.cos(
            4 * np.pi * (ti * i + 2) / 6) + 1) * 1 / np.sqrt((ti * i + 2) + 1)
    
    K1 = np.array([[0.9733,0.1368,0.1110],[-0.8583,1.3540,0.8570]]) # Best Solution
    K2 = np.array([[0.7778,-0.1246,0.0085],[-0.0992,0.2957,0.5439]])
    K = alpha_true[i] * K1 + (1 - alpha_true[i]) * K2
    K_constant = np.array([[0.9106,-0.2211,-0.0829],[-0.3281,0.5162,0.9646]])

    # if leader_heading < 0:
    #     leader_heading = 2*np.pi - np.abs(leader_heading)

    # if follow_heading < 0:
    #     follow_heading = 2*np.pi - np.abs(follow_heading)
    leader_heading = np.abs(leader_heading)
    follow_heading = np.abs(follow_heading)

    error_state = np.array([[leader_x-follow_x],[leader_y-follow_y],[leader_heading-follow_heading]])
    
    # error_state = np.array([[np.cos(follow_heading), np.sin(follow_heading), 0],
    #                        [-np.sin(follow_heading), np.cos(follow_heading), 0],
    #                        [0, 0, 1]])@error_state
    rospy.loginfo("error_state: {}".format(error_state[2,0]))
    
    # if error_state[2,0] > np.pi:
    #     error_state[2,0] = error_state[2,0] - 2*np.pi
    # elif error_state[2,0] < -np.pi:
    #     error_state[2,0] = error_state[2,0] + 2*np.pi

    
    U_F = K@error_state+np.array([[vr_true],[wr_true]])
    #rospy.loginfo("U_F[0] = {}, U_F[1] = {}".format(U_F[0][0],U_F[1][0]))
    Velocity.linear.x = U_F[0][0]/4
    Velocity.angular.z = U_F[1][0]/4

    # Velocity 데이터 저장
    time_data.append(ti * i)  # 시간 저장
    linear_velocity_data.append(U_F[0][0] / 4)  # 선형 속도 저장
    angular_velocity_data.append(U_F[1][0] / 4)  # 각속도 저장

    # 이하 코드 생략


    
    

    i = i+1

    #rospy.loginfo("linear: {}, angular: {}".format(data.linear.x, data.angular.z))
    #rospy.loginfo("Current time: {}, Start time: {}".format(current_time, start_time))

    cmd_pub.publish(Velocity)
    rate.sleep()

# Matplotlib를 사용하여 그래프 그리기
plt.figure(1)
plt.subplot(211)
plt.plot(time_data, linear_velocity_data, label='Linear Velocity')
plt.xlabel('Time (s)')
plt.ylabel('Linear Velocity (m/s)')
plt.legend()
plt.grid()

plt.subplot(212)
plt.plot(time_data, angular_velocity_data, label='Angular Velocity')
plt.xlabel('Time (s)')
plt.ylabel('Angular Velocity (rad/s)')
plt.legend()
plt.grid()

plt.tight_layout()

plt.show()  # 그래프 업데이트

# while not rospy.is_shutdown():
    
#     vr = linear_velocity
#     wr = angular_velocity
    
#     Velocity.linear.x = vr
#     Velocity.angular.z = wr

#     rospy.loginfo("Follow Velocity : linear = {}, angular = {}".format(vr, wr))

#     #rospy.loginfo("linear: {}, angular: {}".format(data.linear.x, data.angular.z))
#     #rospy.loginfo("Current time: {}, Start time: {}".format(current_time, start_time))
#     j = j+1
    
#     cmd_pub.publish(Velocity)
#     rate.sleep()