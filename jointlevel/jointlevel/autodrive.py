#!/usr/bin/env python3
#
#   autodrive.py
#
import rclpy
import traceback
import math
import numpy as np

from rclpy.node                 import Node
from rclpy.executors            import MultiThreadedExecutor
from rclpy.callback_groups      import MutuallyExclusiveCallbackGroup

from nav_msgs.msg               import Odometry
from sensor_msgs.msg            import LaserScan
from geometry_msgs.msg  import Point, Quaternion, Twist
from geometry_msgs.msg  import PoseStamped
from sensor_msgs.msg    import JointState


MAXDIST = 0.1
MAXHEADDIFF = 0.25
LINVEL = 0.5 
ANGVEL = 0.3 # 1/4 rad/s
TDRIVE = 1.5
TSTOP = 1.0

#
#   Custom Node Class
#
class Autodrive(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)

        # Set the initial pose to zero.
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.goal_x = 0.0
        self.goal_y = 0.0
        self.interm_theta = 0.0
        self.goal_theta = 0.0

        # Create the publishers for the wheel commands and the
        # odometry information.
        self.pubcmd_vel = self.create_publisher(Twist, 'cmd_vel', 3)

        # Create different callback groups, each for a different thread.
        # For example, one for "fast" another for "slow" callbacks.  As
        # such, a slow callback will not block a fast callback!  Within
        # a group, subsequent callbacks are held until prior ones end.
        fastgroup = MutuallyExclusiveCallbackGroup()
        slowgroup = MutuallyExclusiveCallbackGroup()

        # Then create the subscribers and assign to the groups.
        # For example:
        #   /odom arrives at 50Hz and has to process quickly.
        #   /scan arrives at  8Hz and may take more time.
        # Note we buffer more message for the fast group (just in case).
        self.create_subscription(
            Odometry,  'odom', self.cb_odommsg, 10, callback_group=fastgroup)
        self.create_subscription(
            PoseStamped,  'goal_pose', self.cb_gpmsg, 1, callback_group=slowgroup)
        # self.create_subscription(
        #    LaserScan, 'scan', self.cb_scanmsg,  1, callback_group=slowgroup)

        # Report and return.
        self.get_logger().info("Autodrive running")

    def distance(self):
        return math.sqrt((self.x - self.goal_x) ** 2 + (self.y - self.goal_y) ** 2)
        
    def heading_diff(self):
        return (self.interm_theta - self.theta) - 2 * np.pi * np.round((self.interm_theta - self.theta) / 2 * np.pi)
    
    def heading_goal_diff(self):
        return (self.goal_theta - self.theta) - 2 * np.pi * np.round((self.goal_theta - self.theta) / 2 * np.pi)
    
    def ang_vel_head(self):
        if ANGVEL < (self.heading_diff() / TDRIVE):
            return ANGVEL
        elif (self.heading_diff() / TDRIVE) < -ANGVEL:
            return -ANGVEL
        return (self.heading_diff() / TDRIVE)
    
    def ang_vel_goal(self):
        if ANGVEL < (self.heading_goal_diff() / TDRIVE):
            return ANGVEL
        elif (self.heading_goal_diff() / TDRIVE) < -ANGVEL:
            return -ANGVEL
        return (self.heading_goal_diff() / TDRIVE)
    
    def sat_vel(self):
        if LINVEL < (self.distance() / TDRIVE):
            return ANGVEL
        elif (self.distance() / TDRIVE) < -ANGVEL:
            return -ANGVEL
        return (self.distance() / TDRIVE)
        
    

    # Shutdown
    def shutdown(self):
        # Nothing to do except shut down the node.
        self.destroy_node()


    # Odometry Message Callback
    def cb_odommsg(self, msg):
        # This will run in the fastgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        try:
            timestamp = msg.header.stamp
            header_frame_id = msg.header.frame_id
            child_frame_id = msg.child_frame_id
            curr_x = msg.pose.pose.position.x
            curr_y = msg.pose.pose.position.y
            curr_z = msg.pose.pose.orientation.z
            curr_w = msg.pose.pose.orientation.w
        except:
            self.get_logger().error("Ill-formed /odom message!")
            return
        self.x = curr_x
        self.y = curr_y
        self.theta = math.atan2(2 * (curr_w * curr_z + self.x * self.y), 1 - 2 * (self.y * self.y + curr_z * curr_z))
        self.interm_theta = math.atan2(self.goal_y - self.y, self.goal_x - self.x)
        # If heading is wrong
        if (MAXHEADDIFF < np.mod(self.heading_diff(), 2 * np.pi) < 2 * np.pi - MAXHEADDIFF) and self.distance() > MAXDIST :
            # Change heading
            msg = Twist()
            msg.linear.x = 0.0
            if (self.theta - self.interm_theta) < 0:
                msg.angular.z = self.ang_vel_head()
            else:
                msg.angular.z = -self.ang_vel_head()
            self.get_logger().info("heading diff:")
            self.get_logger().info(str(np.mod(self.heading_diff(), 2 * np.pi)))
            #self.get_logger().info("linear diff:")
            #self.get_logger().info(str(self.distance()))
            self.pubcmd_vel.publish(msg)
            
        elif self.distance() > MAXDIST:
            # Move to goal
            msg = Twist()
            msg.angular.z = 0.0
            msg.linear.x = self.sat_vel()
            self.pubcmd_vel.publish(msg) 
        
        elif (MAXHEADDIFF < np.mod(self.heading_goal_diff(), 2 * np.pi) < 2* np.pi - MAXHEADDIFF) and self.distance() < MAXDIST:
            # turn in place to the goal
            msg = Twist()
            msg.linear.x = 0.0
            if (self.theta - self.goal_theta) < 0:
                msg.angular.z = self.ang_vel_goal()
            else:
                msg.angular.z = -self.ang_vel_goal()
            self.get_logger().info("goal heading diff:")
            self.get_logger().info(str(np.mod(self.heading_goal_diff(), 2*np.pi)))
            self.pubcmd_vel.publish(msg)    
        else:
             # Stay in place
             self.get_logger().info("GOAL REACHED")
             msg = Twist()
             msg.angular.z = 0.0
             msg.linear.x = 0.0
             self.pubcmd_vel.publish(msg)
        
        
            
    # Goal Pose Message Callback
    def cb_gpmsg(self, msg):
        # This will run in the fastgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        try:
            self.goal_x = msg.pose.position.x
            self.goal_y = msg.pose.position.y
            goal_w = msg.pose.orientation.w
            goal_z = msg.pose.orientation.z
        except:
            self.get_logger().error("Ill-formed /goal_pose message!")
            return
        self.goal_theta = math.atan2(2 * (goal_w * goal_z + self.goal_x * self.goal_y), 1 - 2 * (self.goal_y * self.goal_y + goal_z * goal_z))

    # Lidar Scan Message Callback
    def cb_scanmsg(self, msg):
        # This will run in the slowgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        return


#
#   Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Instantiate the custom node (selecting any name you like).
    node = Autodrive('multithreadednode')

    # Spin the node until interrupted.  To support multiple callback
    # groups, use a multithreaded executor.  The callbacks in each
    # group will thus run in their respective thread.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except BaseException as ex:
        print("Ending due to exception: %s" % repr(ex))
        traceback.print_exc()

    # Shutdown the node and ROS.
    node.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
