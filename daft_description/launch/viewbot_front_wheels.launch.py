"""Launch RVIZ to show the bot URDF

   ros2 launch bot_description viewbot_front_wheels.launch.py

"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory as pkgdir

from launch                             import LaunchDescription
from launch.actions                     import Shutdown
from launch_ros.actions                 import Node


#
# Generate the Launch Description
#
def generate_launch_description():

    ######################################################################
    # SELECT THE OPTIONS

    # Locate the URDF default file.
    urdf = os.path.join(pkgdir('bot_description'),
                        'urdf/bot_front_wheels.urdf')

    # Load the robot's URDF file (XML).
    with open(urdf, 'r') as file:
        robot_description = file.read()

    # Locate the RVIZ configuration file.
    rvizcfg = os.path.join(pkgdir('bot_description'), 'rviz/viewbot.rviz')


    ######################################################################
    # PREPARE THE LAUNCH ELEMENTS

    # Configure a node for the robot_state_publisher.
    node_robot_state_publisher = Node(
        name       = 'robot_state_publisher',
        package    = 'robot_state_publisher',
        executable = 'robot_state_publisher',
        output     = 'screen',
        parameters = [{'robot_description': robot_description}])
        
    # Configure a node for RVIZ
    node_rviz = Node(
        name       = 'rviz',
        package    = 'rviz2',
        executable = 'rviz2',
        output     = 'screen',
        arguments  = ['-d', rvizcfg],
        on_exit    = Shutdown())
   
   # Configure a node for wheelcommand
    node_wheelcommand = Node(
        name       = 'wheelcommand',
        package    = 'lowlevel',
        executable = 'wheelcontrol')
        
    # Configure a node for wheelcommandplus
    node_wheelcommandplus = Node(
        name       = 'wheelcommandplus',
        package    = 'lowlevel',
        executable = 'wheelcontrolplus')
    
    # Configure a node for odometry
    node_odom = Node(
        name       = 'odom',
        package    = 'jointlevel',
        executable = 'odometry')
        
    # Configure a node for gyroscope
    node_gyro = Node(
    name           = 'gyro',
    package        = 'jointlevel',
    executable     = 'gyro')
    
    # Configure a node for autodrive
    node_autodrive = Node(
    name           = 'autodrive',
    package        = 'jointlevel',
    executable     = 'autodrive')
    
    # Configure a node for localization
    node_localization = Node(
    name           = 'localization',
    package        = 'localizationlevel',
    executable     = 'localize')
    
    
    # Configure the standard lidar node.
    # Remap /scanoriginal as the scan data.
    node_lidar = Node(
        name       = 'lidar',
        package    = 'rplidar_ros',
        executable = 'rplidar_composition',
        output     = 'screen',
        parameters = [{'serial_port':      '/dev/ttyUSB0',
                       'serial_baudrate':  115200,          # RPLIDAR A1, A2
                     # 'serial_baudrate':  256000,          # RPLIDAR A3
                       'frame_id':         'lidar',
                       'inverted':         False,
                       'angle_compensate': True,
                       }],
        remappings = [('/scan', '/scanoriginal')])

    # Configure a node for the lidar fix!
    # Remap /scanoriginal as the input, /scan as the output.
    node_lidarfix = Node(
        name       = 'lidarfix',
        package    = 'shared169',
        executable = 'rplidarfix',
        output     = 'screen',
        parameters = [{'delay': 0.033}],
        remappings = [('/scanin',  '/scanoriginal'),
                      ('/scanout', '/scan')])
                      
                      
    # Locate the map.
    mapfile = os.path.join(pkgdir('shared169'), 'maps/mooreB210round234.yaml')
    
    # Prepare Map launch elements

    # The map server publishes an existing map.  It is part of the
    # navigation stack, which requires a lifecycle manager to start.
    node_map_server = Node(
        name       = 'map_server',
        package    = 'nav2_map_server',
        executable = 'map_server',
        output     = 'screen',
        parameters = [{'yaml_filename': mapfile},
                      {'topic_name':    "map"},
                      {'frame_id':      "map"}])

    # The Lifecycle manager allows for a smooth bring-up and shutdown
    # of many components, in this case just the map server.
    node_lifecycle = Node(
        name       = 'lifecycle_manager_localization',
        package    = 'nav2_lifecycle_manager',
        executable = 'lifecycle_manager',
        output     = 'screen',
        parameters = [{'autostart':    True},
                      {'node_names':   ['map_server']}])
    
    # Configure a separate planner node
    node_planner = Node(
    name           = 'planner',
    package        = 'localizationlevel',
    executable     = 'planner')

    # Configure a camera node
    node_detector = Node(
    name           = 'detector',
    package        = 'shared169',
    executable     = 'detector')
    
    


    ######################################################################
    # RETURN THE ELEMENTS, built into a Launch Description list

    return LaunchDescription([
        # Start the robot_state_publisher and RVIZ.
        node_robot_state_publisher,
        # node_rviz,
        node_odom,
        node_wheelcommandplus,
        node_gyro,
        node_autodrive,
        node_lidar,
        node_lidarfix,
        node_map_server,
        node_lifecycle,
        #node_detector
    ])
