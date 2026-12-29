"""Simulation keyboard presets. Ctrl takes priority over Shift."""
from geometry_msgs.msg import Twist

RUN = .50


def velocity(x, y, turn, slow=False, fast=False):
    cmd = Twist()
    if slow:
        mode, forward, side, yaw = 'Slow', .08, .03, .25
    elif fast:
        mode, forward, side, yaw = 'Run', RUN, .09, .80
        # The straight-line benchmark does not qualify reverse or cornering at RUN.
        if x < 0 or y or turn:
            forward = .20
    else:
        mode, forward, side, yaw = 'Walk', .16, .07, .65
    cmd.linear.x = forward*x
    cmd.linear.y = side*y
    cmd.angular.z = yaw*turn
    return mode, cmd
