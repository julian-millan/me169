#!/usr/bin/env python3
#
#   autodrive.py
#
import rclpy
import traceback
import math
import numpy as np
import tf2_ros
import time

from rclpy.node                 import Node
from rclpy.time                 import Time, Duration
from rclpy.executors            import MultiThreadedExecutor
from rclpy.callback_groups      import MutuallyExclusiveCallbackGroup

from nav_msgs.msg               import Odometry
from sensor_msgs.msg            import LaserScan
from geometry_msgs.msg  import Point, Quaternion, Twist
from geometry_msgs.msg  import PoseStamped
from visualization_msgs.msg import MarkerArray
from sensor_msgs.msg    import JointState
from shared169.planartransform import PlanarTransform
from nav_msgs.msg import Path



MAXDIST_BOOST = 0.2
MAXDIST = 0.075
MAXHEADDIFF = 0.125
LINVEL = 0.11
ANGVEL = 1.0
TSTOP = 1.1
TDRIVE = TSTOP + .2
ROBOTWIDTH = .21
STOPDIST = .32
STOPTURNDIST = .15
STOP_ALL_ENUM = 0
STOP_TURN_ENUM = 1
DRIVE_ENUM = 2

KNOWN_OBST = True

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
        self.start_time = 0
        
        # Initialize trajectory phases
        self.phase = 0 # Initialize as pointing phase

        # Initialize path list
        self.path = []
        self.path_idx = 0
        self.boost = 0 # little extra juice for travelling between waypoints

        self.explore = 0
        self.obs_x = 0
        self.obs_y = 0
        self.obs_angle = 0
        
        # Create the publishers for the wheel commands and the
        # odometry information.
        self.pubcmd_vel = self.create_publisher(Twist, 'cmd_vel', 3)
        
        # Start pose publisher
        self.pubpose = self.create_publisher(PoseStamped, 'pose', 10)

        # Replan publisher
        self.pub_new_plan = self.create_publisher(Path, 'new_plan', 1)

        # Create different callback groups, each for a different thread.
        # For example, one for "fast" another for "slow" callbacks.  As
        # such, a slow callback will not block a fast callback!  Within
        # a group, subsequent callbacks are held until prior ones end.
        fastgroup = MutuallyExclusiveCallbackGroup()
        slowgroup = MutuallyExclusiveCallbackGroup()

        self.backup_count = 0
        self.backup_idx = 0

        # Start TF2 Listener
        self.tfBuffer = tf2_ros.Buffer()
        tflisten      = tf2_ros.TransformListener(
            self.tfBuffer, self, spin_thread=True)

        # Then create the subscribers and assign to the groups.
        # For example:
        #   /odom arrives at 50Hz and has to process quickly.
        #   /scan arrives at  8Hz and may take more time.
        # Note we buffer more message for the fast group (just in case).
        
        #self.create_subscription(
        #    Odometry,  'odom', self.cb_odommsg, 10, callback_group=fastgroup)

        # Start subscriber to odom
        self.create_subscription(
            Odometry,  'odom', self.cb_odommsg, 10, callback_group=fastgroup)

        # Update to use our pose message from localize rather than odom
        self.create_subscription(
            PoseStamped,  'pose', self.cb_pmsg, 1, callback_group=fastgroup)
        #self.create_subscription(
        #    MarkerArray,  'planner_visualization_marker_array', self.cb_gpmsg, 1, callback_group=slowgroup)
        self.create_subscription(
            LaserScan, 'scan', self.cb_scanmsg,  1, callback_group=slowgroup)
        # Instead of a pose callback we drive using a path callback
        self.create_subscription(Path,  'path',  self.cb_pathmsg, 1, callback_group=slowgroup)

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
        
        # Create base in odom frame transform object
        odom2base = PlanarTransform.fromPose(msg.pose.pose) 

        try:
            tfmsg = self.tfBuffer.lookup_transform(
            'map', header_frame_id, Time(), timeout = Duration(seconds=5.0))
        except tf2_ros.TransformException as ex:
            self.get_logger().error("Unable to get TF 'map' to 'base'")
            raise ex
        
        map2odom = PlanarTransform.fromTransform(tfmsg.transform)

        # determine the robot pose (base frame) in the map frame
        map2base = map2odom * odom2base
        
        # Create pose message
        pose_msg = PoseStamped()
        pose_msg.header.stamp = timestamp
        pose_msg.header.frame_id = 'map'
        pose_msg.pose = map2base.toPose()
        # Publish pose message
        self.pubpose.publish(pose_msg)

    # Localize Pose Message Callback
    def cb_pmsg(self, msg):
        # This will run in the fastgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        path_count = 0
        self.explore += 1
        pose_transform = map2goal = PlanarTransform.fromPose(msg.pose)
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
        if self.path:
            target = self.path[self.path_idx] # should be zero at the start of each new path object
            self.goal_x = target.pose.position.x
            self.goal_y = target.pose.position.y
            self.goal_theta = 2.0 * math.atan2(target.pose.orientation.z, target.pose.orientation.w)
            self.x = curr_x
            self.y = curr_y
            self.theta = pose_transform.theta()
            self.interm_theta = math.atan2(self.goal_y - self.y, self.goal_x - self.x)

            if self.path_idx == len(self.path) - 1: # Slow down for final approach
                self.boost = 0
        
            #self.get_logger().info('Current phase: %d' % self.phase)
            #self.get_logger().info('Dist: %.2f' % self.distance())

            
            # If heading is wrong
            if self.phase == 0 and self.stop_enum != STOP_TURN_ENUM:
                # Change heading to point to the goal
                msg = Twist()
                msg.linear.x = 0.0
                msg.angular.z = -self.ang_vel()
                self.pubcmd_vel.publish(msg)
                #self.get_logger().info('Heading: %.2f' % self.heading_diff())
                if np.abs(self.heading_diff()) < MAXHEADDIFF: # we have pointed to the goal point, we want a more exact point initially
                    self.phase = 1 # Driving Phase  
                    self.boost = 0.055
    
            elif self.phase == 1 and self.stop_enum == DRIVE_ENUM:
                # Move to goal
                msg = Twist()
                msg.angular.z = -self.ang_vel()
                msg.linear.x = self.sat_vel() + np.sign(self.sat_vel()) * self.boost
                self.pubcmd_vel.publish(msg)
                if self.distance() < MAXDIST and self.path_idx >= len(self.path) - 1: # We are at the goal point, check if we are at the last waypoint
                    self.phase = 2 # move on to final pose
                if self.distance() < MAXDIST_BOOST and self.path_idx < len(self.path) - 1:
                    if self.heading_diff() > 1.75 * MAXHEADDIFF:
                        self.phase = 0
                    else:
                        self.phase = 1
                    if time.time() % 17.5 < 1:
                        localize_time = time.time()
                        while time.time() - localize_time < 1: # wait and localize
                            msg.angular.z = 0.0
                            msg.linear.x = 0.0
                            self.pubcmd_vel.publish(msg)
                            self.get_logger().info("localizing")
                        hunt_time = time.time()
                        while time.time() - hunt_time < 2 * np.pi: # turn all the way around
                            msg.angular.z = ANGVEL  # look around slowly
                            msg.linear.x = 0.0
                            self.pubcmd_vel.publish(msg)
                            self.get_logger().info("looking for treasure")
                        localize_time = time.time()
                        while time.time() - localize_time < 2.5: # wait and localize
                            msg.angular.z = 0.0
                            msg.linear.x = 0.0
                            self.pubcmd_vel.publish(msg)
                            self.get_logger().info("localizing")
                    self.path_idx += 1 # keep moving along way points
                    path_count += 1
                    
            elif self.phase == 2 and self.stop_enum != STOP_TURN_ENUM:  # we should only be here for our last waypoint aka goal point
                # turn in place to the goal
                msg = Twist()
                msg.linear.x = 0.0
                msg.angular.z = -self.ang_vel()
                self.pubcmd_vel.publish(msg)
                #self.get_logger().info('Heading: %.2f' % self.heading_goal_diff())
                if np.abs(self.heading_goal_diff()) < MAXHEADDIFF: # we have pointed to the goal
                    self.phase = 3 # Stand still
                    
            elif self.stop_enum == STOP_ALL_ENUM:
                msg = Twist()
                reverse_time = time.time()
                replan = False
                if self.backup_idx == self.path_idx and self.backup_count > 3: # replan only if we try for a while and we're on the same node
                    replan = True
                while time.time() - reverse_time < 1:
                    msg.linear.x = -0.1
                    msg.angular.z = 0.0
                    self.get_logger().info("Moving Away from an obstacle")
                    self.pubcmd_vel.publish(msg)
                    self.backup_count += 1
                    self.backup_idx = self.path_idx
                self.pubcmd_vel.publish(msg) # We need to stay in place, but keep whatever phase we were in
                if not KNOWN_OBST or replan:    
                    rpmsg = Path()
                    rpmsg.header.stamp = timestamp
                    rpmsg.header.frame_id = header_frame_id
                    rpmsg.poses = self.poses[self.path_idx:]
                    self.pub_new_plan.publish(rpmsg)
                    self.backup_count = 0
                    self.get_logger().info('Backup Index: %.2f' % self.path_idx)
                    self.get_logger().info("replanning")
                self.phase = 0
            
            elif self.stop_enum ==  STOP_TURN_ENUM:
                msg = Twist()
                reverse_time = time.time()
                replan = False
                if self.backup_idx == self.path_idx:
                    replan = True
                while time.time() - reverse_time < 1:
                    msg.linear.x = -0.1
                    msg.angular.z = 0.0
                    self.get_logger().info("Moving Away from an obstacle")
                    self.pubcmd_vel.publish(msg)
                    self.backup_count += 1
                    self.backup_idx = self.path_idx
                self.pubcmd_vel.publish(msg) # We need to stay in place, but keep whatever phase we were in
                if not KNOWN_OBST or replan:    
                    rpmsg = Path()
                    rpmsg.header.stamp = timestamp
                    rpmsg.header.frame_id = header_frame_id
                    rpmsg.poses = self.poses[self.path_idx:]
                    self.pub_new_plan.publish(rpmsg)
                    self.backup_count = 0
                    self.get_logger().info('Backup Index: %.2f' % self.path_idx)
                    self.get_logger().info("replanning")

                self.phase = 0
                
            else:
                # Stay in place, all phases are false or we are at an obstacle
                msg = Twist()
                msg.angular.z = 0.0
                msg.linear.x = 0.0
                self.pubcmd_vel.publish(msg)
        
        
            
    # Former Goal Pose Path Message Callback, Now Path Plan Callback
    def cb_pathmsg(self, msg):
        self.start_time = time.time()
        self.get_logger().info("ayo, start movin")
        # This will run in the slowgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        # Grab the message's time and reference frame.
        #msgtime  = Time().from_msg(msg.header.stamp)
        msgframe = msg.header.frame_id
        self.poses = msg.poses
        self.poses.pop(0)  # we dont need to go to the start node
        self.path_idx = 0
        self.phase = 0 # restart driving algo
        self.path = [] # Stop current driving
        #self.get_logger().info('Path Length: %.2f' % len(poses))
        for pose in self.poses: # this loop runs until the list is empty
            # grab our pose from the message
            if msgframe == 'map': # no need to transform
                map2goal = PlanarTransform.fromPose(pose.pose)
                try:
                    goal_x = map2goal.x()
                    goal_y = map2goal.y()
                    temp_theta = map2goal.theta()
                except:
                    self.get_logger().error("Ill-formed /goal_pose message!")
                    return
                self.path.append(pose)
              
            else: # need to get a transform into map   
                # For ease of processing, convert into a planar transform
                frame2goal = PlanarTransform.fromPose(pose)
            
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
                    pose.pose.position.x = map2goal.x()
                    pose.pose.position.y = map2goal.y()
                    pose.pose.orientation.z = np.sin(map2goal.theta() / 2)
                    pose.pose.orientation.w = np.cos(map2goal.theta() / 2)
                except:
                    self.get_logger().error("Ill-formed /goal_pose message!")
                    return
                self.path.append(pose) # we should have added all our poses to the path object while making sure they're in the right frame
        
        

    # Lidar Scan Message Callback
    def cb_scanmsg(self, msg):
        # This will run in the slowgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        # This will run in the fastgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        #self.get_logger().info("lidar callback")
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
                angle -=  (np.pi / 2)
            else:
                angle += 3 * (np.pi / 2)
            point_x = dist * np.cos(angle)
            point_y = dist * np.sin(angle)
            if np.abs(point_x) < ROBOTWIDTH / 2:
                if point_y > 0 and point_y < STOPDIST:
                    self.stop_enum = STOP_ALL_ENUM
                    interference = True
                    self.obs_angle = angle
                    self.obs_x = point_x
                    self.obs_y = point_y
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
