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
from nav_msgs.msg               import Odometry, OccupancyGrid, PoseStamped
from geometry_msgs.msg  import TransformStamped, Vector3
from scipy.spatial import KDTree
from shapely.geometry   import Point, LineString, Polygon, MultiPolygon
from shapely.prepared   import prep

from astar import AStarNode, astar

######################################################################
#
#   World Definitions
#
#   List of obstacles/objects as well as the start/goal.
#
(xmin, xmax) = (0, 300)
(ymin, ymax) = (0, 300)

MIN_DIST = .3

# Collect all the triangle and prepare (for faster checking).
boxes = prep(MultiPolygon([
    Polygon([[ 2, 6], [ 3, 2], [ 4, 6], [ 2, 6]]),
    Polygon([[ 6, 5], [ 7, 7], [ 8, 5], [ 6, 5]]),
    Polygon([[ 6, 9], [ 8, 9], [ 6, 7], [ 6, 9]]),
    Polygon([[10, 3], [11, 6], [12, 3], [10, 3]])]))

class Node(AStarNode):
    def __init__(self, x, y):
        # Setup the basic A* node.
        super().__init__()

        # Define/remember the state/coordinates (x,y).
        self.x = x
        self.y = y

    ############
    # Utilities:
    # In case we want to print the node.
    def __repr__(self):
        return ("<Point %5.2f,%5.2f>" % (self.x, self.y))

    # Compute/create an intermediate node.  This can be useful if you
    # need to check the local planner by testing intermediate nodes.
    def intermediate(self, other, alpha):
        return Node(self.x + alpha * (other.x - self.x),
                    self.y + alpha * (other.y - self.y))

    # Return a tuple of coordinates, used to compute Euclidean distance.
    def coordinates(self):
        return (self.x, self.y)

    # Compute the relative distance to another node.
    def distance(self, other):
        return math.sqrt(abs(self.x - other.x) ** 2 + abs(self.y - other.y) ** 2)

    ###############
    # A* functions:
    # Actual and Estimated costs.
    def costToConnect(self, other):
        return self.distance(other)

    def costToGoEst(self, other):
        return self.distance(other)

    ################
    # PRM functions:
    # Check whether in free space.
    def inFreespace(self):
        return boxes.disjoint(Point(self.coordinates()))

    # Check the local planner - whether this connects to another node.
    def connectsTo(self, other):
        line = LineString([self.coordinates(), other.coordinates()])
        return boxes.disjoint(line)


######################################################################
#
#   PRM Functions
#
# Create the list of nodes.
def createNodes(N):
    # Add nodes sampled uniformly across the space.
    nodes = []
    count = 0
    while count < N:
        node = Node((np.random.rand() * xmax), (np.random.rand() * ymax))
        if node.inFreespace():
            nodes.append(node)
            count += 1
    return nodes

# Connect the nearest neighbors
def connectNearestNeighbors(nodes, K):
    # Clear any existing neighbors.  Use a set to add below.
    for node in nodes:
        node.neighbors = set()

    # Determine the indices for the K nearest neighbors.  Distance is
    # computed as the Euclidean distance of the coordinates.  This
    # also reports the node itself as the closest neighbor, so add one
    # extra here and ignore the first element below.
    X = np.array([node.coordinates() for node in nodes])
    [dist, idx] = KDTree(X).query(X, k=(K+1))

    # Add the edges.  Ignore the first neighbor (being itself).
    for i, nbrs in enumerate(idx):
        for n in nbrs[1:]:
            if nodes[i].connectsTo(nodes[n]):
                nodes[i].neighbors.add(nodes[n])
                nodes[n].neighbors.add(nodes[i])

# Post Process the Path
def PostProcess(path):
    idx = 0
    while idx + 2 < len(path):
        if path[idx].connectsTo(path[idx + 2]):
            path.remove(path[idx + 1])
        else:
            idx += 1

#
#   Custom Node Class
#
class Planner(Node):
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
        self.create_subscription(
            PoseStamped,  'goal_pose', self.cb_gpmsg, 1, callback_group=slowgroup)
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

    def cb_gpmsg(self, msg):
        msgtime  = Time().from_msg(msg.header.stamp)
        msgframe = msg.header.frame_id
        pose = msg.pose

        if msgframe == 'map': # no need to transform
            map2goal = PlanarTransform.fromPose(pose)
            try:
                self.goal_x = map2goal.x()
                self.goal_y = map2goal.y()
                temp_theta = map2goal.theta()
            except:
                self.get_logger().error("Ill-formed /goal_pose message!")
                return
            self.goal_theta = temp_theta
            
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
            except:
                self.get_logger().error("Ill-formed /goal_pose message!")
                return
            self.goal_theta = temp_theta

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
    node = Planner('multithreadednode')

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
