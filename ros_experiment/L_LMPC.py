import matplotlib.pyplot as plt
import numpy as np
import random
from matplotlib.animation import FuncAnimation
import rospy
from geometry_msgs.msg import Twist, PoseStamped, Pose2D
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
from std_msgs.msg import Float64
import threading
import csv
import scipy as sio

# csv_file = 'Leader_data.csv'

# with open(csv_file, 'w', newline='') as file:
    
#     writer = csv.writer(file)
    
#     writer.writerow('X', 'Y', 'Theta')
    
rospy.init_node("leader")

twist = Twist()

leader_x, leader_y = 1.0, 0.0  # 리더 위치 바꾸기
leader_heading = 0.0

tf = 20
ti = 0.01
tspan = np.arange(0, tf, ti)
sample_size = len(tspan)

X = np.zeros((3, sample_size))

Leader = np.zeros((3, sample_size))
Follower = np.zeros((3, sample_size))

U_leader = np.zeros((2, sample_size))
U_follower = np.zeros((2, sample_size))
U_e = np.zeros((2, sample_size))

Leader[:,0] = np.array([1, 0, 0])
Follower[:,0] = np.array([0, 0, 0])


X[:,0] = Leader[:,0]-Follower[:,0]
x = np.loadtxt('rk[0].csv', delimiter=',')
y = np.loadtxt('rk[1].csv', delimiter=',')
theta = np.loadtxt('rk[2].csv', delimiter=',')
x_dot = np.loadtxt('x_dot.csv', delimiter=',')
y_dot = np.loadtxt('y_dot.csv', delimiter=',')
theta_dot = np.loadtxt('theta_dot.csv', delimiter=',')
alpha = np.loadtxt('parameter_case1.csv', delimiter=',')
alpha_true = np.loadtxt('parameter_real.csv', delimiter=',')

K1 = np.array([[0.9733,0.1368,0.1110],[-0.8583,1.3540,0.8570]]) # Best Solution
K2 = np.array([[0.7778,-0.1246,0.0085],[-0.0992,0.2957,0.5439]]) # Best Solution

K_constant = np.array([[0.9106,-0.2211,-0.0829],[-0.3281,0.5162,0.9646]])



def Eplant(A, x, u):

    dx = A@x+B@u

    return dx


def LFplant(x, u):

    dx1 = u[0] * np.cos(x[2])
    dx2 = u[0] * np.sin(x[2])
    dx3 = u[1]
    dx = np.array([dx1, dx2, dx3])
    return dx


def rke(A, x, u, t):
    k1 = Eplant(A, x, u) * t
    k2 = Eplant(A, x + k1 * 0.5, u) * t
    k3 = Eplant(A, x + k2 * 0.5, u) * t
    k4 = Eplant(A, x + k3, u) * t
    dx = x + ((k1 + k4) / 6 + (k2 + k3) / 3)
    return dx


def rkLF(x, u, t):

    k1 = LFplant(x, u) * t
    k1 = k1.reshape(1,3)[0]
    k2 = LFplant(x + k1 * 0.5, u) * t
    k2 = k2.reshape(1, 3)[0]
    k3 = LFplant(x + k2 * 0.5, u) * t
    k3 = k3.reshape(1, 3)[0]
    k4 = LFplant(x + k3, u) * t
    k4 = k4.reshape(1, 3)[0]
    dx = x + ((k1 + k4) / 6 + (k2 + k3) / 3)
    return dx


m = 3
n = 0.5

B = np.array([[-1, 0], [0, 0], [0, -1]])
Un = np.zeros((1,sample_size))
Un1 = np.zeros((1,sample_size))
Un2 = np.zeros((1,sample_size))



for i in range(sample_size-1):

    Un[0][i] = (0.5 * np.sin(2 * np.pi * (ti * i + 2) / 6 + 1) + 0.5 * np.cos(
        4 * np.pi * (ti * i + 2) / 6) + 1) * 1 / np.sqrt((ti * i + 2) + 1)
    #Un[0][i] = 0.7-Un[0][i]
    Un1[0][i] = 1+Un[0][i] # 실제 부여하는 리더의 선 속도
    Un2[0][i] = 1-Un[0][i] # 실제 부여하는 리더의 각 속도


    if  i<1000 :
        vr_true = Un1[0][i]
        wr_true = Un2[0][i]
        vr = 0 + (m * alpha[i] + n * (1 - alpha[i])) # 제안하는 방법으로부터 추정된 리더의 선 속도
        #vr = x_dot[i]+1-y[i]
        #vr = (y_dot[i]+x[i])/theta_dot[i]
        wr = 1 + theta_dot[i] # 제안하는 방법으로부터 추정된 리더의 각 속도
        K = alpha[i] * K1 + (1 - alpha[i]) * K2
        UL = np.array([vr_true, wr_true])
        UF = K @ X[:, i]+np.array([vr,wr])
        #UF = K @ X[:, i]
        #U = UF - np.array([Un1[0][i], Un2[0][i]])
        U = UF - UL
    else:
        vr = 0
        wr = 0
        UL = np.array([vr, wr])
        UF = K_constant @ X[:, i] + UL
        U = UF

    # 제어 입력

    #UF = K_constant @ X[:, i]



    A = np.array([[0, UF[1], 0],
                    [-UF[1], 0, vr],
                    [0, 0, 0]])

    # 에러 다이나믹스
    X[:, i + 1] = rke(A, X[:, i], U, ti)

    U_leader[:,i] = np.array([vr,wr])
    U_follower[:, i] = UF
    U_e[:,i] = UF - np.array([Un1[0][i], Un2[0][i]])
    Leader[:, i + 1] = rkLF(Leader[:, i], UL, ti)
    Follower[:, i + 1] = rkLF(Follower[:, i], UF, ti)

    #X[:,i+1]=Leader[:,i+1]-Follower[:,i+1]

mse = []
mse1 = []


def calculate_mse(vector_list1, vector_list2):
    if len(vector_list1) != len(vector_list2):
        raise ValueError("Vector lists must have the same length")

    squared_errors = []
    for vec1, vec2 in zip(vector_list1, vector_list2):
        squared_error = sum([(x - y)**2 for x, y in zip(vec1, vec2)])
        squared_errors.append(squared_error)

    mse = sum(squared_errors) / len(vector_list1)
    return mse

for i in range(1000):
    mse.append((Leader[0,i],Leader[1,i]))

    mse1.append((Follower[0,i], Follower[1,i]))

mse1 = calculate_mse(mse,mse1)
print(mse1)

def odom_callback(msg):
    
    global leader_x, leader_y, leader_heading
    leader_x = msg.pose.pose.position.x
    leader_y = msg.pose.pose.position.y

    orientation = msg.pose.pose.orientation
    (roll, pitch, leader_heading) = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])
    
    rospy.loginfo("Leader Position: x={}, y={}, theta ={}".format(leader_x, leader_y, leader_heading))
        
    leader_info_msg = Pose2D() 
    leader_info_msg.x = leader_x
    leader_info_msg.y = leader_y
    leader_info_msg.theta = leader_heading
    leader_pub.publish(leader_info_msg)
    
       
    #     writer = csv.writer(file)
    #     writer.writerow([leader_x, leader_y, leader_heading])
    
cmd_pub = rospy.Publisher("cmd_vel", Twist, queue_size = 1)
Velocity_pub = rospy.Publisher("Velocity_Data", Twist, queue_size = 10)
Position_pub = rospy.Publisher("Position_Data", PoseStamped, queue_size = 10)
Odometry_pub = rospy.Publisher("Odometry", Odometry, queue_size = 10)
leader_pub = rospy.Publisher("leader_info", Pose2D, queue_size= 10)
rospy.Subscriber("odom", Odometry, odom_callback)

rate = rospy.Rate(10)

while not rospy.is_shutdown():
    if i < sample_size:
        vr_true = 0.7 + (0.5 * np.sin(2 * np.pi * (ti * i + 2) / 6 + 1) + 0.5 * np.cos(
            4 * np.pi * (ti * i + 2) / 6) + 1) * 1 / np.sqrt((ti * i + 2) + 1)
        wr_true = 0.7 - (0.5 * np.sin(2 * np.pi * (ti * i + 2) / 6 + 1) + 0.5 * np.cos(
            4 * np.pi * (ti * i + 2) / 6) + 1) * 1 / np.sqrt((ti * i + 2) + 1)
        
        twist.linear.x = vr_true
        twist.angular.z = wr_true
        rospy.loginfo("Leader Position: x={}, y={}".format(Leader[0, i]+1.0, Leader[1, i]))
        rospy.loginfo("Leader Velocity: linear={}, Angular={}".format(vr_true, wr_true))
        
        Velocity = Twist()
        Position = PoseStamped()
        odometry = Odometry()
        leader = Pose2D()
        Velocity.linear.x = vr_true
        Velocity.angular.z = wr_true
        Position.pose.position.x = Leader[0, i]+1.0
        Position.pose.position.y = Leader[1, i]
 
        cmd_pub.publish(twist)
        Velocity_pub.publish(Velocity)
        Position_pub.publish(Position)
        Odometry_pub.publish(odometry) 
        leader_pub.publish(leader)
        i += 1  

    rate.sleep()