#!/usr/bin/env python3
#
#   planner.py
#
import rclpy
import traceback
import math
import numpy as np
import tf2_ros
import time

from rclpy.node                 import Node
from rclpy.qos                  import QoSProfile, DurabilityPolicy
from rclpy.time                 import Time, Duration
from rclpy.executors            import MultiThreadedExecutor
from rclpy.callback_groups      import MutuallyExclusiveCallbackGroup

from geometry_msgs.msg          import Point, Vector3, Pose
from std_msgs.msg               import ColorRGBA
from visualization_msgs.msg     import Marker, MarkerArray
from geometry_msgs.msg  import PoseStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from shared169.planartransform import PlanarTransform
from nav_msgs.msg               import OccupancyGrid
from geometry_msgs.msg  import TransformStamped, Vector3, Point
from nav_msgs.msg import Path
from roboheist_msgs.msg import GameState, RoboHeistInfo, SentryState
from scipy.spatial import KDTree

from localizationlevel.astar import AStarNode, astar
from localizationlevel import vandercorput

######################################################################
#
#   World Definitions
#
#   List of obstacles/objects as well as the start/goal.
#

MIN_DIST = 8
NODES = 400
K = 8
WALLTHRESHOLD = .65
MAP_SIZE = 300
RESOLUTION = 0.0254
MAP_DATA = None
FREE_THRESH = 0.196
GRID_SHIFT = 3.81
TOLERANCE = 5
ROUND_NONE=0
ROUND_MAZE_RUN=1
ROUND_EVADE=2
ROUND_TREASURE_HUNT=3
ROUND_ROBOHEIST=4

EXPLORE = True
KNOWN_OBST = False
EXLORE_TIME = 120


class A_Node(AStarNode):
    def __init__(self, x, y, theta = 0):
        # Setup the basic A* node.
        super().__init__()

        # Define/remember the state/coordinates (x,y).
        self.x = x
        self.y = y
        self.theta = theta

    ############
    # Utilities:
    # In case we want to print the node.
    def __repr__(self):
        return ("<Point %5.2f,%5.2f>" % (self.x, self.y))

    # Compute/create an intermediate node.  This can be useful if you
    # need to check the local planner by testing intermediate nodes.
    def intermediate(self, other, alpha):
        return A_Node(self.x + alpha * (other.x - self.x),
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
    # Check whether in free space, we use grid space, just make sure it's within the walls
    def inFreespace(self):
        if self.x < - GRID_SHIFT + 0.01 or self.x > GRID_SHIFT - 0.01:
            return False
        if self.y < - GRID_SHIFT + 0.01 or self.y > GRID_SHIFT - 0.01:
            return False
        point_u = round((self.x + GRID_SHIFT)  / RESOLUTION)
        point_v = round((self.y + GRID_SHIFT) / RESOLUTION)
        if (6 > point_u or point_u > 294 or 6 > point_v or point_v > 294):
                return False
        if  MAP_DATA is not None and MAP_DATA[point_v, point_u] > FREE_THRESH:
                return False
        if  MAP_DATA is not None and np.any(MAP_DATA[max(0, point_v - MIN_DIST):min(MAP_SIZE, point_v + MIN_DIST + 1), max(0, point_u - MIN_DIST):min(MAP_SIZE, point_u + MIN_DIST + 1)] > FREE_THRESH):
            return False
        return True

    # Check the local planner - whether this connects to another node. We check each pixel along the connection to make sure it isn't in an occupied space.
    def connectsTo(self, other):
        for point in vandercorput.sequence(1 / 9 * self.distance(other)): # from 133b hw3, we bump this up to increase its accuracy
            check_node = self.intermediate(other, point) # get an intermediate point
            check_x = check_node.x + GRID_SHIFT # move frames again
            check_y = check_node.y + GRID_SHIFT # need just the x and y values
            # convert to pixel space and check occupancy
            point_u = round(check_x / RESOLUTION)
            point_v = round(check_y / RESOLUTION)
            if (6 > point_u or point_u > 294 or 6 > point_v or point_v > 294):
                return False
            if  MAP_DATA is not None and np.any(MAP_DATA[max(0, point_v - 4):min(MAP_SIZE, point_v + 5), max(0, point_u - 4):min(MAP_SIZE, point_u + 5)] > FREE_THRESH):
                return False
        return True



######################################################################
#
#   PRM Functions
#
# Create the list of nodes.
def createNodes(N, xmax, ymax):
    # Add nodes sampled uniformly across the space.
    nodes = []
    count = 0
    while count < N:
        node = A_Node((np.random.uniform(-1, 1) * (xmax / 2)), (np.random.uniform(-1, 1) * (ymax / 2)), 0)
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
            # else:
            #     Planner.get_logger().info("no connect")
# Post Process the Path
def PostProcess(path):
    # we want to create more intermediate nodes to keep the robot on track
    i = 0
    while i < len(path) - 2:
        # we could add three nodes for every connection?
        new_node = path[i].intermediate(path[i+1], 0.5 * np.random.uniform(0.5, 1.5)) # random place in the grid between the two
        if not new_node.inFreespace() or not new_node.connectsTo(path[i]) or not new_node.connectsTo(path[i+1]): # is our new node good?
            # if not, try again
            continue
        path.insert(i+1, new_node) # insert our new now, bumping the second node to third etc
        i +=2 # increment to skip over the new node



#
#   Custom Node Class
#
class Planner(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)

        fastgroup = MutuallyExclusiveCallbackGroup()
        mediumgroup = MutuallyExclusiveCallbackGroup()
        slowgroup = MutuallyExclusiveCallbackGroup()
        replangroup = MutuallyExclusiveCallbackGroup()

        # Start TF2 Listener
        self.tfBuffer = tf2_ros.Buffer()
        tflisten      = tf2_ros.TransformListener(
            self.tfBuffer, self, spin_thread=True)

        # Static broadcaster
        self.statictfbroadcaster = StaticTransformBroadcaster(self)

        # Initialize map2grid as an identity transform
        self.map2grid = PlanarTransform.unity()
        
        self.pubpath = self.create_publisher(Path, 'path', 1)

        # Which way is the sentry heading
        self.sentry_dir = 0
        
        self.goal_path = None
        self.goal_heading = False # are we heading to the goal?


        quality = QoSProfile(durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        depth=1)
        self.create_subscription(
        OccupancyGrid, '/map', self.cb_mapmsg, quality)
        self.create_subscription(
            PoseStamped,  'pose', self.cb_pmsg, 1, callback_group=fastgroup)
        self.create_subscription(
            PoseStamped,  'goal_pose', self.cb_gpmsg, 1, callback_group=slowgroup)
        # Prepare the publisher (latching for new subscribers).
        self.pubmarker = self.create_publisher(
            MarkerArray, '/planner_visualization_marker_array', 1)
        self.create_subscription(
            GameState, '/game_state', self.cb_gsmsg, 1, callback_group=mediumgroup)
        self.create_subscription(
            SentryState, '/sentry_state', self.cb_ssmsg, 1, callback_group=mediumgroup)
        self.create_subscription(
            OccupancyGrid, '/occupancy_map', self.cb_ommsg, 1, callback_group=slowgroup)
        self.create_subscription(
            Path, '/new_plan', self.cb_rpmsg, 1, callback_group=replangroup)
        


    # Shutdown
    def shutdown(self):
        # Nothing to do except shut down the node.
        self.destroy_node() 

    def cb_rpmsg(self, msg):
        self.get_logger().info("replan callback")
        start_node = A_Node(self.curr_x, self.curr_y)
        new_pose = PoseStamped()
        new_pose.header.frame_id = msg.header.frame_id
        new_pose.header.stamp = msg.header.stamp # keeping time may be useful for avoiding the sentry
        new_pose.pose.position.x = start_node.x
        new_pose.pose.position.y = start_node.y # carry over our position
        end_node = A_Node(msg.poses[0].pose.position.x, msg.poses[0].pose.position.y)
        nodes = createNodes(NODES * 1.5, self.width * self.res, self.height * self.res)
        nodes.append(start_node)
        nodes.append(end_node)
        connectNearestNeighbors(nodes, K*2)
        path = astar(nodes, start_node, end_node)
        while not path: # do this while updating current position until we get something
            start_node = A_Node(self.curr_x, self.curr_y)
            new_pose = PoseStamped()
            new_pose.header.frame_id = msg.header.frame_id
            new_pose.header.stamp = msg.header.stamp # keeping time may be useful for avoiding the sentry
            new_pose.pose.position.x = start_node.x
            new_pose.pose.position.y = start_node.y # carry over our position
            nodes = createNodes(NODES * 2, self.width * self.res, self.height * self.res)
            nodes.append(start_node)
            nodes.append(end_node)
            connectNearestNeighbors(nodes, K*2)
            path = astar(nodes, start_node, end_node)
        if not path:
            self.get_logger().error("Unable to find a path!")
        else:
            pose_list = []
            for node in path:
                new_pose = PoseStamped()
                new_pose.header.frame_id = msg.header.frame_id
                new_pose.header.stamp = msg.header.stamp # keeping time may be useful for avoiding the sentry
                new_pose.pose.position.x = node.x
                new_pose.pose.position.y = node.y # carry over our position
                pose_list.append(new_pose)
            pose_list.extend(msg.poses[1:])
            for pose in pose_list:
                node = A_Node(pose.pose.position.x, pose.pose.position.y)
                path.append(node)
        path.pop(1)
        #pose_list.pop(1)
        if not self.goal_path or self.goal_heading == True: # don't publish a replan if we are processing a goal path
            self.pubwaypoints(path)
            path_poses = Path()
            path_poses.header.frame_id = 'map'
            path_poses.poses = pose_list
            self.pubpath.publish(path_poses)
            self.get_logger().info("Path published")

    def cb_ommsg(self, ommsg):
        self.get_logger().info('Occupancy Map Received!')
        self.map_data = np.array(ommsg.data).reshape(self.height, self.width)
        global MAP_DATA
        MAP_DATA = self.map_data

    def cb_gsmsg(self, gsmsg):
        self.round = gsmsg.round
        self.playing = gsmsg.playing
        self.run = gsmsg.run
        self.gameclock = gsmsg.gameclock
        self.gamelength = gsmsg.gamelength

    def cb_ssmsg(self, ssmsg):
        try:
            amplitude = ssmsg.info.active if ssmsg.info.active else 0
            if not ssmsg.info.active:
                self.get_logger().info("no sensor info")
        except:
            self.get_logger().error('Incorrect Sentry State Message')
        self.sentry_dir = np.sign(amplitude) # should be positive 1 or negative 1 depending on CW or CCW
        self.get_logger().info('Sentry State Received!')

    # Map Message Callback    
    def cb_mapmsg(self, mapmsg):
        # The point of this callback is to store map2grid transfrom and nearest wall points

        # Grab the map info.
        self.width    = mapmsg.info.width
        self.height   = mapmsg.info.height
        self.res      = mapmsg.info.resolution
        self.orig_map_data = np.array(mapmsg.data).reshape(self.height, self.width)
        self.map_data = self.orig_map_data
        global MAP_DATA
        MAP_DATA = self.map_data
        
        global RESOLUTION
        RESOLUTION = self.res
        map2grid = PlanarTransform.fromPose(mapmsg.info.origin)
        # Initialize our wall point storage, each row is like an x,y mapping to a point on the map
        self.map2grid = map2grid
        # Create a big w
        #self.walls = prep(Polygon([[0, 0], [0, self.height * self.res], [self.width * self.res, self.height * self.res], [self.width * self.res, 0], [0, 0]]))

        # Broadcast the static map2grid transform.
        tfmsg = TransformStamped()
        tfmsg.header.stamp    = mapmsg.header.stamp
        tfmsg.header.frame_id = 'map'
        tfmsg.child_frame_id  = 'grid'
        tfmsg.transform       = map2grid.toTransform()
        self.statictfbroadcaster.sendTransform(tfmsg)

    # Goal Pose Message Callback
    def cb_gpmsg(self, msg):
        # Get the start time
        start_time = time.time()
        msgtime  = Time().from_msg(msg.header.stamp)
        msgframe = msg.header.frame_id
        pose = msg.pose
        self.get_logger().info("Path time baby")

        if msgframe == 'map': # no need to transform
            map2goal = PlanarTransform.fromPose(pose)
            try:
                goal_x = map2goal.x()
                goal_y = map2goal.y()
                temp_theta = map2goal.theta()
                goal_w = np.cos(temp_theta / 2)
                goal_z = np.sin(temp_theta / 2)
            except:
                self.get_logger().info("shit broke")
                return
            self.goal_theta = temp_theta
            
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
                goal_x = map2goal.x()
                goal_y = map2goal.y()
                goal_w = np.cos(temp_theta / 2)
                goal_z = np.sin(temp_theta / 2)
                temp_theta = map2goal.theta()
            except:
                self.get_logger().error("Ill-formed /goal_pose message!")
                return
            self.goal_theta = temp_theta

        
        while MAP_DATA is None:
            self.get_logger().info("No Map data")

        # Create all nodes we need 
        nodes = createNodes(NODES * 2, self.width * self.res, self.height * self.res)

        if EXPLORE == True:
            # Explore the map, moving to each node in a 9x9 grid
            x_vals = [0.0, -0.4 * self.width * RESOLUTION / 2, 0.4 * self.width * RESOLUTION / 2, -0.55 * self.width * RESOLUTION / 2]
            y_vals = [-0.1 * self.height * RESOLUTION / 2, -0.55 * self.height * RESOLUTION / 2, -.25 * self.height * RESOLUTION / 2, 0.5 * self.height * RESOLUTION / 2]
            explore_nodes = []
            if self.sentry_dir < 0:  # moving clockwise?
                # send the robot right first
                first_node = A_Node(-0.25, 0.55 * self.height * RESOLUTION / 2)
                second_node = A_Node(0.4 * self.width * RESOLUTION / 2, 0.5 * self.height * RESOLUTION / 2)
                third_node = A_Node(0.4 * self.width * RESOLUTION / 2, 0.25 * self.height * RESOLUTION / 2)
                fourth_node = A_Node(0.4 * self.width * RESOLUTION / 2, -0.1 * self.height * RESOLUTION / 2)
                fifth_node = A_Node(0.4 * self.width * RESOLUTION / 2, -0.55 * self.height * RESOLUTION / 2)
                sixth_node = A_Node(0.0, -0.55 * self.height * RESOLUTION / 2)
                seventh_node = A_Node(-0.3 * self.width * RESOLUTION / 2, -0.4 * self.height * RESOLUTION / 2)
                eighth_node = A_Node(-0.4 * self.width * RESOLUTION / 2, -0.1 * self.height * RESOLUTION / 2)
                ninth_node = A_Node(-0.05 * self.width * RESOLUTION / 2, 0.3 * self.height * RESOLUTION / 2)

            else: # send it left, the goal is to follow the sentry
                first_node = A_Node(-0.25, 0.55 * self.height * RESOLUTION / 2)
                second_node = A_Node(-0.4 * self.width * RESOLUTION / 2, 0.5 * self.height * RESOLUTION / 2)
                third_node = A_Node(-0.4 * self.width * RESOLUTION / 2, 0.25 * self.height * RESOLUTION / 2)
                fourth_node = A_Node(-0.4 * self.width * RESOLUTION / 2, -0.1 * self.height * RESOLUTION / 2)
                fifth_node = A_Node(-0.3 * self.width * RESOLUTION / 2, -0.4 * self.height * RESOLUTION / 2)
                sixth_node = A_Node(0.0, -0.55 * self.height * RESOLUTION / 2)
                seventh_node = A_Node(0.3 * self.width * RESOLUTION / 2, -0.6 * self.height * RESOLUTION / 2)
                eighth_node = A_Node(0.35 * self.width * RESOLUTION / 2, -0.1 * self.height * RESOLUTION / 2)
                ninth_node = A_Node(0.4 * self.width * RESOLUTION / 2, 0.35 * self.height * RESOLUTION / 2)
                
            explore_nodes.append(first_node)
            explore_nodes.append(second_node)
            explore_nodes.append(third_node)
            explore_nodes.append(fourth_node)
            explore_nodes.append(fifth_node)
            explore_nodes.append(sixth_node)
            explore_nodes.append(seventh_node)
            explore_nodes.append(eighth_node)
            explore_nodes.append(ninth_node)
            mid_path = []
            for node in explore_nodes:
                # Check to see if each node is in freespace, otherwise ignore
                # self.get_logger().info('node x: %.2f' % node.x)
                # self.get_logger().info('node y: %.2f' % node.y)
                if node.inFreespace():
                    mid_path.append(node)
                    nodes.append(node)
            count = 0
            explore_path = [A_Node(self.curr_x, self.curr_y)]
            explore_path.append(mid_path[0])
            self.pubwaypoints(mid_path)
            connectNearestNeighbors(nodes, K* 1.5)
            while count < len(mid_path) - 1:
                # Always access last node, in case we skip one because we can't find a path
                start_node = explore_path[len(explore_path) - 1]
                end_node = mid_path[count + 1]
                if isinstance(start_node, list):
                    start_node = start_node[0]
                self.get_logger().info(str(start_node))
                temp_path = astar(nodes, start_node, end_node)
                if not temp_path:
                    self.get_logger().error("Unable to find a path!")
                else:
                    for node in temp_path:
                        explore_path.append(node)
                count += 1
                    # Make sure we add the last node in the path
            explore_path.append(mid_path[len(mid_path) - 1])
            self.get_logger().info('explore path length: %.2f' % len(explore_path))
            self.pubwaypoints(explore_path)

            # Turn our list of nodes into Poses so we can add them to our publish message
            path_poses = Path()
            pose_list = []
            for node in explore_path:
                new_pose = PoseStamped()
                new_pose.header.frame_id = msg.header.frame_id
                new_pose.header.stamp = msg.header.stamp # keeping time may be useful for avoiding the sentry
                new_pose.pose.position.x = node.x
                new_pose.pose.position.y = node.y # carry over our position
                pose_list.append(new_pose)
            path_poses.header.frame_id = 'map'
            path_poses.poses = pose_list
            while not self.run: # wait for the motion part of the game to start
                self.get_logger().info("waiting for game start")
                continue
            self.pubpath.publish(path_poses)
            self.get_logger().info("Explore Path published")        

        # Keep callback in place until two minutes has passed or until we reach the last explore node
        while time.time() - start_time < EXLORE_TIME or A_Node((self.curr_x), (self.curr_y), 0).distance(explore_path[len(explore_path) - 1]) < 0.1:
            continue
        self.get_logger().info("done exploring")
        start_node = A_Node(self.curr_x, self.curr_y, self.theta)
        # Publish one pose with our current position to stop the driving
        path_poses = Path()
        pose_list = []
        new_pose = PoseStamped()
        new_pose.header.frame_id = msg.header.frame_id
        new_pose.header.stamp = msg.header.stamp # keeping time may be useful for avoiding the sentry
        new_pose.pose.position.x = start_node.x
        new_pose.pose.position.y = start_node.y # carry over our position
        pose_list.append(new_pose)
        path_poses.header.frame_id = 'map'
        path_poses.poses = pose_list
        self.pubpath.publish(path_poses)
        self.get_logger().info("Stopping exploration")

        # This takes us straight to the end point
        helper_node = A_Node(0.45 * self.width * RESOLUTION / 2, 0.15 * self.height * RESOLUTION / 2)
        goal_node = A_Node(goal_x, goal_y, self.goal_theta) # should only need the coordinate points for path planning

        # Try more exact planning for a goal pose
        #self.get_logger().info('node x: %.2f' % goal_node.x)
        #self.get_logger().info('y: %.2f' % goal_node.y)
        nodes = createNodes(NODES, self.width * RESOLUTION, self.height * RESOLUTION)
        nodes.append(start_node)
        nodes.append(helper_node)
        nodes.append(goal_node)
        connectNearestNeighbors(nodes, K+2)
        self.goal_path = astar(nodes, start_node, goal_node)
        while not self.goal_path:
            nodes.append(start_node)
            nodes.append(goal_node)
            connectNearestNeighbors(nodes, K+2)
            self.get_logger().error("Unable to find a path!")
            self.goal_path = astar(nodes, start_node, goal_node)
        self.get_logger().info('path list length: %.2f' % len(self.goal_path))
        #self.get_logger().info("We made the path")

        # If unable to connect, show the part explored.
        if not self.goal_path:
            self.get_logger().error("Unable to find a path!")

        # Post Process the path.
        #PostProcess(path)
        self.pubwaypoints(self.goal_path)
        # Turn our list of nodes into Poses so we can add them to our publish message
        path_poses = Path()
        pose_list = []
        for node in self.goal_path:
            new_pose = PoseStamped()
            new_pose.header.frame_id = msg.header.frame_id
            new_pose.header.stamp = msg.header.stamp # keeping time may be useful for avoiding the sentry
            new_pose.pose.position.x = node.x
            new_pose.pose.position.y = node.y # carry over our position
            pose_list.append(new_pose)
        path_poses.header.frame_id = 'map'
        path_poses.poses = pose_list
        self.pubpath.publish(path_poses)
        self.get_logger().info("Path published")
        self.goal_heading = True

    # Utility to publish a list of (x,y) waypoints. Purely visual (only on RVIZ)
    def pubwaypoints(self, waypoints, timestamp = None):
        # Grab a timestamp, if none was passed.
        if timestamp is None:
            timestamp = self.get_clock().now().to_msg()

        # Create the marker message.
        markermsg = Marker()
        markermsg.header.stamp    = timestamp
        #markermsg.header.frame_id = 'map'
        markermsg.header.frame_id = 'map'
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
            temp_point = Point()
            temp_point.x = pt.x
            temp_point.y = pt.y
            temp_point.z = 0.0
            markermsg.points.append(temp_point)

        # Add the marker message to a marker array (could add more).
        markerarraymsg = MarkerArray()
        markerarraymsg.markers.append(markermsg)

        # Send the marker array.
        self.pubmarker.publish(markerarraymsg)

    def cb_pmsg(self, msg):
        try:
            self.curr_x = msg.pose.position.x
            self.curr_y = msg.pose.position.y
            pose_transform = PlanarTransform.fromPose(msg.pose)
            self.theta = pose_transform.theta()
        except:
            self.get_logger().error("Ill-formed /scan message!")

#
#   Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Instantiate the custom node (selecting any name you like).
    custom_node = Planner('multithreadednode')

    # Spin the node until interrupted.  To support multiple callback
    # groups, use a multithreaded executor.  The callbacks in each
    # group will thus run in their respective thread.
    executor = MultiThreadedExecutor()
    executor.add_node(custom_node)
    try:
        executor.spin()
    except BaseException as ex:
        print("Ending due to exception: %s" % repr(ex))
        traceback.print_exc()

    # Shutdown the node and ROS.
    custom_node.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()   
