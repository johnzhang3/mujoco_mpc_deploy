"""nav_msgs stand-ins (fields used by go2interface)."""
from geometry_msgs.msg import PoseWithCovariance, Twist


class TwistWithCovariance:
    def __init__(self):
        self.twist = Twist()


class Odometry:
    def __init__(self):
        self.pose = PoseWithCovariance()
        self.twist = TwistWithCovariance()
