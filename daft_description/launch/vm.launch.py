"""
   ros2 launch bot_description vm.launch.py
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
        
    # Configure a node for RVIZ
    node_rviz = Node(
        name       = 'rviz',
        package    = 'rviz2',
        executable = 'rviz2',
        output     = 'screen',
        arguments  = ['-d', rvizcfg],
        on_exit    = Shutdown())
    
    # Configure a node for localization
    node_localization = Node(
    name           = 'localization',
    package        = 'localizationlevel',
    executable     = 'localize')
    
    # Configure a separate planner node
    node_planner = Node(
    name           = 'planner',
    package        = 'localizationlevel',
    executable     = 'planner')

    ######################################################################
    # RETURN THE ELEMENTS, built into a Launch Description list

    return LaunchDescription([
        node_rviz,
        node_localization,
        node_planner
    ])
