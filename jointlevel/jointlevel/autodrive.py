#!/usr/bin/env python3
#
#   autodrive.py
#
import rclpy
import traceback
import math
import numpy as np
import tf2_ros

from rclpy.node                 import Node
from rclpy.time                 import Time, Duration
from rclpy.executors            import MultiThreadedExecutor
from rclpy.callback_groups      import MutuallyExclusiveCallbackGroup

from nav_msgs.msg               import Odometry
from sensor_msgs.msg            import LaserScan
from geometry_msgs.msg  import Point, Quaternion, Twist
from geometry_msgs.msg  import PoseStamped
from sensor_msgs.msg    import JointState
from shared169.planartransform import PlanarTransform


MAXDIST = 0.03
MAXHEADDIFF = 0.1
LINVEL = 0.25
ANGVEL = 0.7
TSTOP = 1.1
TDRIVE = TSTOP + .2
ROBOTWIDTH = .2
STOPDIST = .1
STOPTURNDIST = .2
STOP_ALL_ENUM = 0
STOP_TURN_ENUM = 1
DRIVE_ENUM = 2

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
        self.max_scan_val = 0.0
        self.min_scan_val = 0
        self.num_points = 0
        self.stop_enum = DRIVE_ENUM
        self.angle_start = 0.0
        self.angle_end = 0.0
        self.angle_incr = 0.0
        
        # Initialize trajectory phases
        self.phase = 0 # Initialize as pointing phase
        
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
        
        #self.create_subscription(
        #    Odometry,  'odom', self.cb_odommsg, 10, callback_group=fastgroup)
        
        # Update to use our pose message from localize rather than odom
        self.create_subscription(
            PoseStamped,  'pose', self.cb_pmsg, 1, callback_group=fastgroup)
        self.create_subscription(
            PoseStamped,  'goal_pose', self.cb_gpmsg, 1, callback_group=slowgroup)
        self.create_subscription(
            LaserScan, 'scan', self.cb_scanmsg,  1, callback_group=slowgroup)
        

        # Report and return.
        self.get_logger().info("Autodrive running")

    def distance(self):
        return math.sqrt((self.x - self.goal_x) ** 2 + (self.y - self.goal_y) ** 2)
        
    def heading_diff(self):
        diff = (self.interm_theta - self.theta) - 2 * np.pi * np.round((self.interm_theta - self.theta) / (2 * np.pi))
        if np.abs(diff) > np.pi:
            diff = np.sign(diff) * np.mod(diff, np.pi) # make sure our heading is always within the right range of pi to -pi
        return diff
    
    def heading_goal_diff(self):
        diff = (self.goal_theta - self.theta) - 2 * np.pi * np.round((self.goal_theta - self.theta) / (2 * np.pi))
        if np.abs(diff) > np.pi:
            diff = np.sign(diff) * np.mod(diff, np.pi) # make sure our heading is always within the right range of pi to -pi
        return diff
    
    def sat_vel(self):
        if LINVEL < (self.distance() / TDRIVE):
            return LINVEL
        elif (self.distance() / TDRIVE) < -LINVEL:
            return -LINVEL
        return (self.distance() / TDRIVE)
    
    def ang_vel(self):
        if self.phase == 2: # us theta for the goal
            if ANGVEL < (self.heading_goal_diff() / TDRIVE):
                return ANGVEL
            if (self.heading_goal_diff() / TDRIVE) < -ANGVEL:
                return -ANGVEL
            return (self.heading_goal_diff() / TDRIVE)
        else:
            if ANGVEL < (self.heading_diff() / TDRIVE):
                return ANGVEL
            if (self.heading_diff() / TDRIVE) < -ANGVEL:
                return -ANGVEL
            return (self.heading_diff() / TDRIVE)
        
    

    # Shutdown
    def shutdown(self):
        # Nothing to do except shut down the node.
        self.destroy_node()


    # Localize Pose Message Callback
    def cb_pmsg(self, msg):
        # This will run in the fastgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        try:
            timestamp = msg.header.stamp
            header_frame_id = msg.header.frame_id
            #child_frame_id = msg.child_frame_id
            curr_x = msg.pose.position.x
            curr_y = msg.pose.position.y
            curr_z = msg.pose.orientation.z
            curr_w = msg.pose.orientation.w
        except:
            self.get_logger().error("Ill-formed /pose message!")
            return
        self.x = curr_x
        self.y = curr_y
        self.theta = math.atan2(2 * (curr_w * curr_z + self.x * self.y), 1 - 2 * (self.y * self.y + curr_z * curr_z))
        self.interm_theta = math.atan2(self.goal_y - self.y, self.goal_x - self.x)
        
        self.get_logger().info('Heading: %.2f' % self.heading_diff())
        self.get_logger().info('Current phase: %d' % self.phase)
        
        # If heading is wrong
        if self.phase == 0 and self.stop_enum != STOP_TURN_ENUM:
            # Change heading to point to the goal
            msg = Twist()
            msg.linear.x = 0.0
            msg.angular.z = -self.ang_vel()
            self.pubcmd_vel.publish(msg)
            if np.abs(self.heading_diff()) < MAXHEADDIFF: # we have pointed to the goal point
                self.phase = 1 # Driving Phase  
  
        elif self.phase == 1 and self.stop_enum == DRIVE_ENUM:
            # Move to goal
            msg = Twist()
            msg.angular.z = -self.ang_vel()
            msg.linear.x = self.sat_vel()
            self.pubcmd_vel.publish(msg)
            if self.distance() < MAXDIST: # We are at the goal point
                self.phase = 2 # Posing phase
                 
        elif self.phase == 2 and self.stop_enum != STOP_TURN_ENUM:
            # turn in place to the goal
            msg = Twist()
            msg.linear.x = 0.0
            msg.angular.z = -self.ang_vel()
            self.pubcmd_vel.publish(msg)
            if np.abs(self.heading_goal_diff()) < MAXHEADDIFF: # we have pointed to the goal
                self.phase = 3 # Stand still
                
        elif self.stop_enum == STOP_ALL_ENUM or self.stop_enum == STOP_TURN_ENUM:
            msg = Twist()
            msg.linear.x = 0.0
            msg.angular.z = 0.0
            self.get_logger().info("At an obstacle")
            self.pubcmd_vel.publish(msg) # We need to stay in place, but keep whatever phase we were in
            
        else:
            # Stay in place, all phases are false or we are at an obstacle
            msg = Twist()
            msg.angular.z = 0.0
            msg.linear.x = 0.0
            if self.distance() > MAXDIST: # We have a new goal point
               self.phase = 0 # Go back to the start, pointing phase
            self.pubcmd_vel.publish(msg)
        
        
            
    # Goal Pose Message Callback
    def cb_gpmsg(self, msg):
        # This will run in the slowgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        # Grab the message's time and reference frame.
        msgtime  = Time().from_msg(msg.header.stamp)
        msgframe = msg.header.frame_id
        # grab our pose from the message
        pose = msg.pose
        
        if msgframe == 'map': # no need to transform
            map2goal = PlanarTransform.fromPose(pose)
            try:
                self.goal_x = map2goal.x()
                self.goal_y = map2goal.y()
                temp_theta = map2goal.theta()
                goal_w = np.cos(temp_theta / 2)
                goal_z = np.sin(temp_theta / 2)
            except:
                self.get_logger().error("Ill-formed /goal_pose message!")
                return
            self.goal_theta = math.atan2(2 * (goal_w * goal_z + self.goal_x * self.goal_y), 1 - 2 * (self.goal_y * self.goal_y + goal_z * goal_z))
            
        else: # need to get a transform into map   
            # For ease of processing, convert into a planar transform
            frame2goal = PlanarTransform.fromPose(pose)
        
            # Start TF2 Listener
            self.tfBuffer = tf2_ros.Buffer()
            tflisten      = tf2_ros.TransformListener(
                self.tfBuffer, self, spin_thread=True)
           
            try:
                tfmsg = self.tfBuffer.lookup_transform(
                'map', msgframe, Time(), timeout = Duration(seconds=5.0))
            except tf2_ros.TransformException as ex:
                self.get_logger().error("Unable to get TF 'map' to 'base'")
                raise ex

            # For ease of processing, convert into a planar transform
            map2frame = PlanarTransform.fromTransform(tfmsg.transform)
            # Concatenate
            map2goal = map2frame * frame2goal # should be planar transform with parent goal and child odom
            # Now redefine our goal values
        
            try:
                self.goal_x = map2goal.x()
                self.goal_y = map2goal.y()
                temp_theta = map2goal.theta()
                goal_w = np.cos(temp_theta / 2)
                goal_z = np.sin(temp_theta / 2)
            except:
                self.get_logger().error("Ill-formed /goal_pose message!")
                return
            self.goal_theta = math.atan2(2 * (goal_w * goal_z + self.goal_x * self.goal_y), 1 - 2 * (self.goal_y * self.goal_y + goal_z * goal_z))
        
        

    # Lidar Scan Message Callback
    def cb_scanmsg(self, msg):
        # This will run in the slowgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        # This will run in the fastgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        try:
            timestamp = msg.header.stamp
            self.max_scan_val = msg.range_max
            self.min_scan_val = msg.range_min
            self.num_points = len(msg.ranges)
            self.angle_start = msg.angle_min
            self.angle_end = msg.angle_max
            self.angle_incr = msg.angle_increment
            
        except:
            self.get_logger().error("Ill-formed /scan message!")
            return
        interference = False
        for idx, dist in enumerate(msg.ranges):
            if dist > self.max_scan_val or dist < self.min_scan_val:
                continue
            angle = self.angle_start + self.angle_incr * idx
            if angle > 0:
                angle -= np.pi
            else:
                angle += np.pi
            point_x = dist * np.cos(angle)
            point_y = dist * np.sin(angle)
            if np.abs(point_x) < ROBOTWIDTH / 2:
                if point_y > 0 and point_y < STOPDIST:
                    self.stop_enum = STOP_ALL_ENUM
                    interference = True
            if np.sqrt(point_x ** 2 + point_y ** 2) < STOPTURNDIST:
                self.stop_enum = STOP_TURN_ENUM
                interference = True
                return
        if interference == False:
            self.stop_enum = DRIVE_ENUM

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
