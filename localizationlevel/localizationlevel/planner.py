#!/usr/bin/env python3
#
#   planner.py
#
import random
import rclpy
import traceback
import math
import numpy as np
import tf2_ros

from rclpy.node                 import Node
from rclpy.qos                  import QoSProfile, DurabilityPolicy
from rclpy.time                 import Time, Duration
from rclpy.executors            import MultiThreadedExecutor
from rclpy.callback_groups      import MutuallyExclusiveCallbackGroup

from geometry_msgs.msg          import Point, Vector3, Pose
from std_msgs.msg               import ColorRGBA
from visualization_msgs.msg     import Marker, MarkerArray
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from shared169.planartransform import PlanarTransform
from nav_msgs.msg               import Odometry, OccupancyGrid
from geometry_msgs.msg  import TransformStamped, Vector3







#
#   Custom Node Class
#
class Localize(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)

        fastgroup = MutuallyExclusiveCallbackGroup()
        slowgroup = MutuallyExclusiveCallbackGroup()

        # Static broadcaster
        self.statictfbroadcaster = StaticTransformBroadcaster(self)

        # Initialize map2grid as an identity transform
        self.map2grid = PlanarTransform.unity()

        quality = QoSProfile(durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        depth=1)
        self.create_subscription(
        OccupancyGrid, '/map', self.cb_mapmsg, quality)
        # Prepare the publisher (latching for new subscribers).
        self.pubmarker = self.create_publisher(
        MarkerArray, '/visualization_marker_array', 1)



    # Shutdown
    def shutdown(self):
        # Nothing to do except shut down the node.
        self.destroy_node() 
    

    # Map Message Callback    
    def cb_mapmsg(self, mapmsg):
        # The point of this callback is to store map2grid transfrom and nearest wall points

        # Grab the map info.
        width    = mapmsg.info.width
        height   = mapmsg.info.height
        res      = mapmsg.info.resolution
        map2grid = PlanarTransform.fromPose(mapmsg.info.origin)
        self.map2grid = map2grid

        # Broadcast the static map2grid transform.
        tfmsg = TransformStamped()
        tfmsg.header.stamp    = mapmsg.header.stamp
        tfmsg.header.frame_id = 'map'
        tfmsg.child_frame_id  = 'grid'
        tfmsg.transform       = map2grid.toTransform()
        self.statictfbroadcaster.sendTransform(tfmsg)





    # Utility to publish a list of (x,y) waypoints. Purely visual (only on RVIZ)
    def pubwaypoints(self, waypoints, timestamp = None):
        # Grab a timestamp, if none was passed.
        if timestamp is None:
            timestamp = self.get_clock().now().to_msg()

        # Create the marker message.
        markermsg = Marker()
        markermsg.header.stamp    = timestamp
        #markermsg.header.frame_id = 'map'
        markermsg.header.frame_id = 'grid'
        # ALTERNATIVELY, you can use any frame as reference!  If your
        # computation is in 'grid' frame, select that!  AND make sure
        # you have previously broadcast the static TF (see the
        # mapsubscriber_sample.py code).

        markermsg.ns     = 'waypoints'      # Choose an appropriate namespace
        markermsg.id     = 0                # Overwrite data with the same ID

        markermsg.action = Marker.ADD
        markermsg.type   = Marker.POINTS
        markermsg.pose   = Pose()
        markermsg.scale  = Vector3(x=0.03, y=0.03, z=0.03)
        markermsg.color  = ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0)

        markermsg.points = []   # For POINTS, draw points at p0, p1, p2, etc.

        for pt in waypoints:
            markermsg.points.append(Point(x=pt[0], y=pt[1], z=0.0))

        # Add the marker message to a marker array (could add more).
        markerarraymsg = MarkerArray()
        markerarraymsg.markers.append(markermsg)

        # Send the marker array.
        self.pubmarker.publish(markerarraymsg)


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
