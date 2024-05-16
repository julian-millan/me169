#!/usr/bin/env python3
#
#   localize.py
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

from nav_msgs.msg               import Odometry, OccupancyGrid
from sensor_msgs.msg            import LaserScan
from geometry_msgs.msg  import Point, Quaternion, Twist
from geometry_msgs.msg  import PoseStamped
from geometry_msgs.msg  import PoseWithCovarianceStamped
from sensor_msgs.msg    import JointState
from shared169.planartransform import PlanarTransform

from tf2_ros            import TransformBroadcaster
from geometry_msgs.msg  import TransformStamped, Vector3

from geometry_msgs.msg          import Point, Vector3, Pose
from std_msgs.msg               import ColorRGBA
from visualization_msgs.msg     import Marker, MarkerArray

from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster



# No idea if any of these numbers are right yet
DT = 0.3
T_LOCALIZE = 1.0
BIG_FRAC = (DT * 2) / T_LOCALIZE
SMALL_FRAC = DT / T_LOCALIZE
VERY_SMALL_FRAC = (DT * 0.5) / T_LOCALIZE
WALLTHRESHOLD = .65
MAXDIST = .5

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
        
        # Initialize map message data
        self.map_data = None 

        self.update_fraction = SMALL_FRAC
        
        # Create different callback groups, each for a different thread.
        # For example, one for "fast" another for "slow" callbacks.  As
        # such, a slow callback will not block a fast callback!  Within
        # a group, subsequent callbacks are held until prior ones end.
        fastgroup = MutuallyExclusiveCallbackGroup()
        slowgroup = MutuallyExclusiveCallbackGroup()
        mediumgroup = MutuallyExclusiveCallbackGroup()
        
        # Start TF2 Listener
        self.tfBuffer = tf2_ros.Buffer()
        tflisten      = tf2_ros.TransformListener(
            self.tfBuffer, self, spin_thread=True)
        
            
        # Initialize the transform broadcasters
        self.tfbroadcaster = TransformBroadcaster(self) 
        self.tfbroadcaster_lidar = TransformBroadcaster(self) 

        # Static broadcaster
        self.statictfbroadcaster = StaticTransformBroadcaster(self)

        
        # Initialize map2odom as an identity transform
        self.map2odom = PlanarTransform.unity()

        # Initialize map2grid as an identity transform
        self.map2grid = PlanarTransform.unity()

        # Initialize our wall point storage, each row is like an x,y mapping to a point on the map
        self.wallpts = self.wallpts = np.zeros((0,2), dtype=np.int)

        # Intialize storing our wall points in a map as well
        self.wallptmap = None 
        
        # Start subscriber to odom
        self.create_subscription(
            Odometry,  'odom', self.cb_odommsg, 10, callback_group=fastgroup)
        
        # Start pose publisher
        self.pubpose = self.create_publisher(PoseStamped, 'pose', 10)
           
        # Subscrbe to 2D Post Estimate    
        self.create_subscription(
            PoseWithCovarianceStamped, 'initialpose', self.cb_estmsg, 10, callback_group=mediumgroup)

        # Subscribe to scan
        self.create_subscription(
            LaserScan, 'scan', self.cb_scanmsg,  1, callback_group=slowgroup)
            
        # Create a subscriber for the map data.  Note this topic uses
        # a quality of service with durability TRANSIENT_LOCAL
        # allowing new subscribers to get the last sent message.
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
        
        # determine the robot pose (base frame) in the map frame
        map2base = self.map2odom * odom2base
        
        # Create pose message
        pose_msg = PoseStamped()
        pose_msg.header.stamp = timestamp
        pose_msg.header.frame_id = 'map'
        pose_msg.pose = map2base.toPose()
        # Publish pose message
        self.pubpose.publish(pose_msg)

    def nearestwallpt(self, u, v):
        return self.wallpts[np.argmin(np.sum((np.array([u,v]) - self.wallpts)**2, axis=1))]
    
    def basicLeastSquares(self, r, p):
        N = len(r)

        Rx = np.sum(val for val, _ in r) / N
        Ry = np.sum(val for _, val in r) / N
        Px = np.sum(val for val, _ in p) / N
        Py = np.sum(val for _, val in p) / N
        RR = np.sum(val_x ** 2 + val_y ** 2 for val_x, val_y in p) / N
        RP = np.sum(r[idx][0] * p[idx][1] - r[idx][1] * p[idx][0] for idx in range(N)) / N

        delta_theta = ((RP - (Rx * Py - Ry * Px)) / (RR - (Rx ** 2 + Ry ** 2))) * self.update_fraction
        delta_x = (Px - Rx + Ry * delta_theta) * self.update_fraction
        delta_y = (Py - Ry - Rx * delta_theta) * self.update_fraction

        return delta_x, delta_y, delta_theta


    # Lidar Scan Message Callback
    def cb_scanmsg(self, msg):
        # This will run in the slowgroup thread.
        # Grab the timestamp, wheel and gyro position/velocities.
        # DO NOT PROCESS SCAN DATA FOR NOW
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
            self.broadcast(timestamp)
            return
            
        # Try to find transform
        try:
            tfmsg = self.tfBuffer.lookup_transform(
            'odom', 'lidar', Time(), timeout = Duration(seconds=5.0))
        except:
            self.get_logger().error("Unable to get TF 'odom' to 'lidar'")
            self.broadcast(timestamp)
            return
        
        # Create a map to lidar transform   
        odom2lidar = PlanarTransform.fromTransform(tfmsg.transform)  
        map2lidar = self.map2odom * odom2lidar
        
        # use msg.ranges to access points. each indices correspond to angle, each value at each point is a distance
        # convert grid space in x y
        # convert to u,v
        # filter out by position
        # get nearest wall point
        # put delta x and delta y and delta theta in a transform object, this is our "delta" from the handout
        # from the handout, r is our scan points, p are the wall points (see map callback)
        # N is the total number of scan points
        # final goal is to update map2odom to a new transform, based upon the equations in the localize handout
        # We want to use R, P, RP, etc (the summations) from the least based squares method to get delta
        
        r = []
        p = []
        idx = 0 # start loop
        increment = 5 # how often are we taking points?
        if self.wallptmap is not None:
            while idx < self.num_points:
                dist = msg.ranges[idx]
                if dist > msg.range_max or dist < msg.range_min:
                    idx += increment # move forward
                    continue
                angle = self.angle_start + self.angle_incr * idx
                idx += increment # move forward
                #if angle > 0:
                #    angle -=  (np.pi / 2)
                #else:
                #    angle += 3 * (np.pi / 2)
                point_x = dist * np.cos(angle)
                point_y = dist * np.sin(angle)
                lidar2grid = map2lidar.inv() * self.map2grid
                point_x, point_y = lidar2grid.inv().inParent(point_x, point_y)
                #self.get_logger().info("points: %dx%d" % (point_x, point_y))
                point_u = round(point_x / self.res)
                point_v = round(point_y / self.res)
                if (0 > point_u or point_u > 299 or 0 > point_v or point_v > 299):
                    continue
                uw, vw = self.wallptmap[point_v, point_u]
                dist = np.sqrt((point_x - (uw * self.res)) ** 2 + (point_y - (vw * self.res)) ** 2)
                if dist > MAXDIST:
                    continue
                r.append((point_x, point_y))
                p.append((uw * self.res, vw * self.res))
            if len(r) > 1:
                delta_x, delta_y, delta_theta = self.basicLeastSquares(r, p)
                pt = PlanarTransform.basic(delta_x, delta_y, delta_theta)
                self.map2odom = self.map2grid * pt * self.map2grid.inv() * self.map2odom
                
        # Updating this at the end should allow one pass with BIG_FRAC if it gets set to that
        self.update_fraction = SMALL_FRAC # Keep the odometry from drifting, with reasonable lidar data
        self.publines(p, r, timestamp=timestamp)
        self.broadcast(timestamp)

    def broadcast(self, timestamp):
        # Create the transform and broadcast (reuse the time stamp).
        trans = TransformStamped()
        trans.header.stamp            = timestamp
        trans.header.frame_id         = 'map'
        trans.child_frame_id          = 'odom'
        
        # publish map2odom
        trans.transform = self.map2odom.toTransform()
        self.tfbroadcaster.sendTransform(trans)

    # Estimated Pose Message Callback
    def cb_estmsg(self, msg):
        self.get_logger().info('est pose')
        # This will run in the slowgroup thread.
        map2base_pose = PoseStamped()
        try:
            timestamp = msg.header.stamp
        
        except:
            self.get_logger().error("Ill-formed /initialpose message!")
            return
        
        self.update_fraction = BIG_FRAC # After a pose reset , when the human input has added uncertainty
        try:
             tfmsg = self.tfBuffer.lookup_transform(
             'odom', 'base', Time(), timeout = Duration(seconds=5.0))
        except tf2_ros.TransformException as ex:
            self.get_logger().error("Unable to get TF 'odom' to 'base'")
            raise ex
        
        # For ease of processing, convert into a planar transform
        odom2base = PlanarTransform.fromTransform(tfmsg.transform)
        map2base_pose.pose = msg.pose.pose
        map2base = PlanarTransform.fromPose(map2base_pose.pose)

        base2odom = odom2base.inv()
        map2odom = map2base * base2odom
        
        # Update our new framing
        self.map2odom = map2odom
        self.broadcast(timestamp)
     
    # Map Message Callback    
    def cb_mapmsg(self, mapmsg):
        # The point of this callback is to store map2grid transfrom and nearest wall points

        # Grab the map info.
        width    = mapmsg.info.width
        height   = mapmsg.info.height
        res      = mapmsg.info.resolution
        map2grid = PlanarTransform.fromPose(mapmsg.info.origin)
        self.map2grid = map2grid
        self.res = res

        # Broadcast the static map2grid transform.
        tfmsg = TransformStamped()
        tfmsg.header.stamp    = mapmsg.header.stamp
        tfmsg.header.frame_id = 'map'
        tfmsg.child_frame_id  = 'grid'
        tfmsg.transform       = map2grid.toTransform()
        self.statictfbroadcaster.sendTransform(tfmsg)


        # Report.
        self.get_logger().info("Received the map: %dx%d" % (width, height))
        self.get_logger().info("  resolution %4.3fm -> %5.3fm x %5.3fm" %
                               (res, res * width, res * height))
        self.get_logger().info("  grid origin at %s" % map2grid)
        
        # Store the map data for now
        self.map_data = mapmsg.data

        self.map_data = np.array(self.map_data).reshape(height, width)
        #self.map_data = np.flip(self.map_data, axis=0)
        
        # Begin collecting wall points
        for v in range(height):
            for u in range(width):
                if self.map_data[v, u] > WALLTHRESHOLD:
                # Also check the adjacent pixels in a 3x3 grid.
                    adjacent = self.map_data[max(0, v - 1):min(height, v + 2), max(0, u - 1):min(width, u + 2)]
                    if not np.all(adjacent > WALLTHRESHOLD):
                        self.wallpts = np.vstack([self.wallpts, np.array([u,v])])
        
        # We want to precompute a map of wall points as well
        self.wallptmap = np.zeros((height, width, 2)) # set to proper size based upon the map
        for v in range(height):
            for u in range(width):
                self.wallptmap[v,u] = self.nearestwallpt(u,v)


        # map data needs to be converted to a 2D array
        # WALLTHRESHOLD IS A COLOR VALUE, i think its how dark a wall space or something NOT a wall space must be
        # see wallpts section of the handout
        # Utility to publish a list of (x1,y1) to (x2,y2) lines

    def publines(self, points1, points2, timestamp = None):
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

        markermsg.ns     = 'lines'          # Choose an appropriate namespace
        markermsg.id     = 0                # Overwrite data with the same ID

        markermsg.action = Marker.ADD
        markermsg.type   = Marker.LINE_LIST
        markermsg.pose   = Pose()
        markermsg.scale  = Vector3(x=0.03, y=0.03, z=0.03)
        markermsg.color  = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)

        markermsg.points = []   # For LINE_LIST, connect p0-p1, p2-p3, etc.

        for (pt1,pt2) in zip(points1, points2, strict=True):
            markermsg.points.append(Point(x=pt1[0], y=pt1[1], z=0.0))
            markermsg.points.append(Point(x=pt2[0], y=pt2[1], z=0.0))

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
        
