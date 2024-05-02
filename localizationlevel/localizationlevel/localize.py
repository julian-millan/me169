#!/usr/bin/env python3
#
#   localize.py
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

from tf2_ros            import TransformBroadcaster
from geometry_msgs.msg  import TransformStamped, Vector3


#
#   Custom Node Class
#
class Localize(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)
        
        # Set the initial pose to zero
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        # Create different callback groups, each for a different thread.
        # For example, one for "fast" another for "slow" callbacks.  As
        # such, a slow callback will not block a fast callback!  Within
        # a group, subsequent callbacks are held until prior ones end.
        fastgroup = MutuallyExclusiveCallbackGroup()
        slowgroup = MutuallyExclusiveCallbackGroup()
        
        # Start TF2 Listener
        self.tfBuffer = tf2_ros.Buffer()
        tflisten      = tf2_ros.TransformListener(
            self.tfBuffer, self, spin_thread=True)
            
        # Initialize the transform broadcaster
        self.tfbroadcaster = TransformBroadcaster(self) 
        
        # Initialize transform from map to odom frame
        #try:
        #    tfmsg = self.tfBuffer.lookup_transform(
        #    'map', 'odom', Time(), timeout = Duration(seconds=5.0))
        #except tf2_ros.TransformException as ex:
        #    self.get_logger().error("Unable to get TF 'map' to 'odom'")
        #    raise ex
        
        # Store this as an identity transform
        self.identity = PlanarTransform.unity()
        
        # Start subscriber to odom
        self.create_subscription(
            Odometry,  'odom', self.cb_odommsg, 10, callback_group=fastgroup)
        
        # Start pose publisher
        self.pubpose = self.create_publisher(PoseStamped, 'pose', 1)
        
        # Subscribe to scan
        self.create_subscription(
            LaserScan, 'scan', self.cb_scanmsg,  1, callback_group=slowgroup)
        
        # Subscrbe to 2D Post Estimate    
        self.create_subscription(
            PoseStamped,  'clicked_point', self.cb_estmsg, 1, callback_group=slowgroup) # Right now we are guessing the name of this
     
     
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
        odom2base = PlanarTransform.basic(curr_x, curr_y, 2.0 * math.atan2(curr_z, curr_w))
        
        # determine the robot pose (base frame) in the map frame
        map2base = self.identity * odom2base
        
        # Create pose message
        pose_msg = PoseStamped()
        pose_msg.header.stamp = timestamp
        pose_msg.header.frame_id = 'map'
        pose_msg.pose = map2base.toPose()
        # Publish pose message
        self.pubpose.publish(pose_msg)
    
    
    
    # Lidar Scan Message Callback
    def cb_scanmsg(self, msg):
        # This will run in the slowgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        # DO NOT PROCESS SCAN DATA FOR NOW
        try:
             timestamp = msg.header.stamp
        #    self.max_scan_val = msg.range_max
        #    self.min_scan_val = msg.range_min
        #    self.num_points = len(msg.ranges)
        #    self.angle_start = msg.angle_min
        #    self.angle_end = msg.angle_max
        #    self.angle_incr = msg.angle_increment
        #    
        except:
            self.get_logger().error("Ill-formed /scan message!")
            return       
        # Create the transform and broadcast (reuse the time stamp).
        trans = TransformStamped()
        trans.header.stamp            = timestamp
        trans.header.frame_id         = 'map'
        trans.child_frame_id          = 'odom'
        # simply broadcast the map to odom frame to TF
        trans.transform = self.identity.toTransform()
        self.tfbroadcaster.sendTransform(trans)   
    
    def cb_estmsg(self, msg):
        # This will run in the slowgroup thread.
        try:
            timestamp = msg.header.stamp
        
        except:
            self.get_logger().error("Ill-formed /clicked_point message!")
            return
        # Create the transform and broadcast (reuse the time stamp).
        trans = TransformStamped()
        trans.header.stamp            = timestamp
        trans.header.frame_id         = 'map'
        trans.child_frame_id          = 'odom'
        # simply broadcast the map to odom frame to TF
        trans.transform = self.identity.toTransform()
        self.tfbroadcaster.sendTransform(trans)
          
        
 
 
 
#
#   Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Instantiate the custom node (selecting any name you like).
    node = Localize('multithreadednode')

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
        
