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
