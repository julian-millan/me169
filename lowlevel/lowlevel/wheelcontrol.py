#!/usr/bin/env python3
#
#   wheelcontrol_skeleton.py
#
#   THIS IS A SKELETON ONLY.  PLEASE COPY/RENAME AND THEN EDIT!
#
#   Node:       /wheelcontrol
#   Publish:    /wheel_state            sensor_msgs/JointState
#               /wheel_desired          sensor_msgs/JointState
#   Subscribe:  /wheel_command          sensor_msgs/JointState
#
#   Other Inputs:   Encoder Channels (GPIO)
#   Other Outputs:  Motor Driver Commands (via I2C)
#
import rclpy
import traceback
import pigpio

from math import pi

from lowlevel.encoders import Encoder
from lowlevel.driver  import Driver

from rclpy.node         import Node
from sensor_msgs.msg    import JointState


#
#   Constants
#
# Left/right definitions
LEFT   = 0
RIGHT  = 1
MOTORS = 2

LEFTNAME  = 'leftwheel'
RIGHTNAME = 'rightwheel'
MOTORNUM  = {LEFTNAME:LEFT, RIGHTNAME:RIGHT}
assert MOTORS == len(MOTORNUM)

# Desired loop rates
SERVORATE    = 200.0            
PUBLISHRATE  =  50.0
PUBLISHCYCLE = int(SERVORATE / PUBLISHRATE)

# Others?
#FIXME: DO YOU NEED ANY OTHER CONSTANTS?
MAX_TIME_DIFF = 0.25 # now - cmdtime
ENCODER_CNT_PER_REV =
DT = 0.01


#
#   Utilities
#
def sat(x, limit):
    # Saturate the value to +/- the limit.
    return min(max(x, -limit), limit)

def inflate(x, offset):
    # Add the offset in each direction, leaving just a tiny deadband.
    if   (x >  1.0): return (x + offset)
    elif (x < -1.0): return (x - offset)
    else:            return (x)


#
#   Wheel Control Node Class
#
class WheelControlNode(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)

        # Incoming commands.
        self.cmdvel  = [0.0, 0.0]
        self.cmdtime = [self.get_clock().now(), self.get_clock().now()]

        # Initialize any other state variables.
        #FIXME: WHAT VARIABLES DO YOU NEED TO INITIALIZE/SAVE?
        
        # Additional State Variables
	self.pos = [0.0, 0.0]  # Current wheel positions in radians
	self.vel = [0.0, 0.0]  # Current wheel velocities in rad/s

	self.pos_des = [0.0, 0.0]  # Desired wheel positions in radians
	self.vel_des = [0.0, 0.0]  # Desired wheel velocities in rad/s

	self.pwm_des = [0.0, 0.0]  # Desired PWM values for left and right wheels
        
        # Initialize variables to store previous encoder reading and time
        self.prev_encoder_left = self.encoder.left()
        self.prev_encoder_right = self.encoder.right()

        self.pubcount = 0               # Publishing counter

        # Initialize the I/O objects for the encoders/motors.
        self.encoder = Encoder()
        self.driver  = Driver()

        # Create the publishers for the actual and (internal) desired.
        self.pubdes = self.create_publisher(JointState, '/wheel_desired', 10)
        self.pubact = self.create_publisher(JointState, '/wheel_state',   10)

        # Create a subscriber to listen to wheel commands.
        self.subcmd = self.create_subscription(
            JointState, '/wheel_command', self.cb_cmdmsg, 10)

        # Create the timer to drive the node.
        self.timer = self.create_timer(1/SERVORATE, self.cb_timer)
        self.dt    = self.timer.timer_period_ns * 1e-9

        # Report and return.
        self.get_logger().info("Wheel control running with dt %fs (%fHz)" %
                               (self.dt, 1.0/self.dt))

    # Shutdown
    def shutdown(self):
        # Destroy the timer.
        self.timer.destroy()

        # Clean up the low level.
        self.driver.shutdown()
        self.encoder.shutdown()

        # Finally, shut down the node.
        self.destroy_node()


    # Command subscription callback
    def cb_cmdmsg(self, msg):
        # Check the message structure.
        assert len(msg.name) == len(msg.velocity), \
            "Wheel command msg name/velocity must have same length"

        # Note the current time (to timeout the command).
        now = self.get_clock().now()

        # Extract and save the velocity commands at this time.
        for i in range(len(msg.name)):
            mtr = MOTORNUM[msg.name[i]]
            self.cmdvel[mtr]  = msg.velocity[i]
            self.cmdtime[mtr] = now


    # Timer callback
    def cb_timer(self):
        # Grab the current time.
        now = self.get_clock().now()

        # There is a lot of work to be done here!!!
        #FIXME: LOT OF CODING
        
        # Read encoder value
        left_encoder_value = self.encoder.left()
        right_encoder_value = self.encoder.right()

        # Convert encoder reading to motor position in radians
        self.pos[LEFT] = (left_encoder_value / ENCODER_CNT_PER_REV) * (2 * pi)
        self.pos[RIGHT] = (right_encoder_value / ENCODER_CNT_PER_REV) * (2 * pi)

        # Calculate change in encoder readings over 1 cycle
        left_encoder_change = left_encoder_value - self.prev_encoder_left
        right_encoder_change = right_encoder_value - self.prev_encoder_right

        # Convert change in encoder readings to motor velocity in rad/s
        self.vel[LEFT] = (left_encoder_change / self.dt) * (2 * pi)
        self.vel[RIGHT] = (right_encoder_change / self.dt) * (2 * pi)
        
        # Compare to desired values
        self.vel_des[LEFT] = self.cmdvel[0]
        self.vel_des[RIGHT] = self.cmdvel[1]
        
        # Check command time
        if self.get_clock().now - self.cmdtime[0] > MAX_TIME_DIFF:
        	self.cmdvel = [0.0, 0.0]
        
        # Integrate desired velocity into desired position
        self.pos_des[LEFT] += self.dt * self.vel_des[LEFT]
        self.pos_des[RIGHT] += self.dt * self.vel_des[RIGHT]
        

        # Update last_encoder_value for next cycle
        self.prev_encoder_left = left_encoder_value
        self.prev_encoder_right = right_encoder_value
        

        #FIXME: END UP WITH THE PWM COMMANDS...
        
        self.pwn_des[] = mx + b

        # Send the PWM.
        self.driver.pwm(self.pwm_des[LEFT], self.pwm_des[RIGHT])

        # Publish the actual and desired wheel states
        self.pubcount = (self.pubcount + 1) % PUBLISHCYCLE
        if not self.pubcount:
            msg = JointState()
            msg.header.stamp = now.to_msg()
            msg.name         = [LEFTNAME,  RIGHTNAME]

            msg.position     = [self.pos[LEFT], self.pos[RIGHT]]
            msg.velocity     = [self.vel[LEFT], self.vel[RIGHT]]
            msg.effort       = []
            self.pubact.publish(msg)

            msg.position     = [self.pos_des[LEFT], self.pos_des[RIGHT]]
            msg.velocity     = [self.vel_des[LEFT], self.vel_des[RIGHT]]
            msg.effort       = [self.pwm_des[LEFT], self.pwm_des[RIGHT]]
            self.pubdes.publish(msg)


#
#   Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Instantiate the DEMO node.
    node = WheelControlNode('wheelcontrol')

    # Spin the node until interrupted.
    try:
        rclpy.spin(node)
    except BaseException as ex:
        print("Ending due to exception: %s" % repr(ex))
        traceback.print_exc()

    # Shutdown the node and ROS.
    node.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
