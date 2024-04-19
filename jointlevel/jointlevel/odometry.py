#!/usr/bin/env python3
#
#   odometry_skeleton.py
#
#   THIS IS A SKELETON ONLY.  PLEASE COPY/RENAME AND THEN EDIT!
#
#   Odometry node.  This
#   (a) converts both a body velocity command to wheel velocity commands.
#   (b) estimates the body velocity and pose from the wheel motions
#       and the gyroscope.
#
#   Node:       /odometry
#   Publish:    /odom                   geometry_msgs/TransJointState
#               TF odom -> base         geometry_msgs/TransformStamped
#               /wheel_command          sensor_msgs/JointState
#   Subscribe:  /cmd_vel                geometry_msgs/Twist
#               /wheel_state            sensor_msgs/JointState
#
import rclpy
import traceback

from math import pi, sin, cos
import numpy as np

from rclpy.node         import Node
from tf2_ros            import TransformBroadcaster
from geometry_msgs.msg  import Point, Quaternion, Twist
from geometry_msgs.msg  import TransformStamped, Vector3
from nav_msgs.msg       import Odometry
from sensor_msgs.msg    import JointState


#
#   Constants
#
R = 0.03125         # Wheel diameter of 6.5 cm.
d = 0.0650        # Halfwidth between wheels of 7  cm, adjusted to 0.0650 in 4.1
LEFT = 0
RIGHT = 1
SOMETHING = 0.0
DT = 0.01


#
#   Odometry Node Class
#
class OdometryNode(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)

        # Set the initial pose to zero.
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.delta_p = 0.0
        self.delta_theta = 0.0
        self.wheel_speed = [0.0, 0.0]
        self.old_wheel_pos = [0.0, 0.0]

        # Create the publishers for the wheel commands and the
        # odometry information.
        self.pubwcmd = self.create_publisher(JointState, 'wheel_command', 3)
        self.pubodom = self.create_publisher(Odometry, 'odom', 10)

        # Initialize the transform broadcaster
        self.tfbroadcaster = TransformBroadcaster(self)

        # Create the subscribers to listen to wheel state and twist
        # comamnds.
        self.subwact = self.create_subscription(
            JointState, 'wheel_state', self.cb_wheelmsg, 10)
        self.subvcmd = self.create_subscription(
            Twist, 'cmd_vel', self.cb_vcmdmsg, 10)

        # Report and return.
        self.get_logger().info("Odometry running")

    # Shutdown
    def shutdown(self): 
        # Nothing to do except shut down the node.
        self.destroy_node()


    # Velocity Command Message Callback
    def cb_vcmdmsg(self, msg):
        # Grab the forward and spin (velocity) commands.
        vxcmd = msg.linear.x
        wzcmd = msg.angular.z

        # Do the transform
        left_wheel_speed = (1 / R) * (vxcmd - d * wzcmd)
        right_wheel_speed = (1 / R) * (vxcmd + d * wzcmd)

        # Update wheel speeds
        self.wheel_speed[LEFT] = left_wheel_speed
        self.wheel_speed[RIGHT] = right_wheel_speed

        # Create the wheel command msg and publish.  Note the incoming
        # message does not have a time stamp, so generate one here.
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['leftwheel', 'rightwheel']
        msg.position = []
        msg.velocity = [self.wheel_speed[LEFT], self.wheel_speed[RIGHT]]
        msg.effort =[]
        self.pubwcmd.publish(msg)


    # Wheel State Message Callback
    def cb_wheelmsg(self, msg):
        # Grab the timestamp, wheel and gyro position/velocities.
        try:
            timestamp = msg.header.stamp
            lpsi      = msg.position[msg.name.index('leftwheel')]
            lpsi_dot  = msg.velocity[msg.name.index('leftwheel')]
            rpsi      = msg.position[msg.name.index('rightwheel')]
            rpsi_dot  = msg.velocity[msg.name.index('rightwheel')]
            # theta     = msg.position[msg.name.index('gyro')]
            # omega     = msg.velocity[msg.name.index('gyro')]
        except:
            self.get_logger().error("Ill-formed /wheel_state message!")
            return

        #FIXME: Convert to get a forward distance and heading change.
                
        # Calculate delta p using old wheel speed and new wheel speed
        self.delta_p = (R / 2) * ((lpsi - self.old_wheel_pos[LEFT]) + (rpsi - self.old_wheel_pos[RIGHT]))
        gyro_angle = msg.position[2]
        self.delta_theta = gyro_angle - self.theta
        self.theta = gyro_angle
        
        # Same with delta theta
        # self.delta_theta = (R / (2 * d)) * (-1 * (lpsi - self.old_wheel_pos[LEFT]) + (rpsi - self.old_wheel_pos[RIGHT]))
        self.old_wheel_pos[LEFT] = lpsi
        self.old_wheel_pos[RIGHT] = rpsi
        
        delta_x = self.delta_p * np.cos(self.theta + (self.delta_theta / 2)) #* np.sinc(self.delta_theta / 2)
        delta_y = self.delta_p * np.sin(self.theta + (self.delta_theta / 2)) #* np.sinc(self.delta_theta / 2)

        #FIXME: Update the robot pose

        self.x     = self.x + delta_x
        self.y     = self.y + delta_y
        
        print('computed: ', self.theta)
        print('joint message: ', msg.position[2])
        
        # Get actual values
        (vxact, wzact) = np.array([[R / 2, R / 2], [-1 * R / (2 * d), R / (2 * d)]]) @ np.array([lpsi_dot, rpsi_dot])
        
        
        timestamp = msg.header.stamp
        

        # Create the odometry msg and publish (reuse the time stamp).
        msg = Odometry()
        msg.header.stamp            = timestamp
        msg.header.frame_id         = 'odom'
        msg.child_frame_id          = 'base'
        msg.pose.pose.position.x    = self.x
        msg.pose.pose.position.y    = self.y
        msg.pose.pose.orientation.z = np.sin(gyro_angle / 2)
        msg.pose.pose.orientation.w = np.cos(gyro_angle / 2)
        msg.twist.twist.linear.x    = vxact
        msg.twist.twist.angular.z   = wzact
        self.pubodom.publish(msg)

        # Create the transform and broadcast (reuse the time stamp).
        trans = TransformStamped()
        trans.header.stamp            = timestamp
        trans.header.frame_id         = 'odom'
        trans.child_frame_id          = 'base'
        trans.transform.translation.x = self.x
        trans.transform.translation.y = self.y
        trans.transform.rotation.z    = np.sin(gyro_angle / 2)
        trans.transform.rotation.w    = np.cos(gyro_angle / 2)
        self.tfbroadcaster.sendTransform(trans)


#
#   Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Instantiate the DEMO node.
    node = OdometryNode('odometry')

    # Spin the node until interrupted.
    try:
        rclpy.spin(node)
    except BaseException as ex:
        print("Ending due to exception: %s" % repr(ex))
        traceback.print_exc()

    # Shutdown the node and ROS.
    node.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
