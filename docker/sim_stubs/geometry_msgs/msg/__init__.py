"""geometry_msgs stand-ins (fields used by go2interface)."""


class Vector3:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class Point(Vector3):
    pass


class Quaternion:
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x, self.y, self.z, self.w = x, y, z, w


class Pose:
    def __init__(self):
        self.position = Point()
        self.orientation = Quaternion()


class PoseWithCovariance:
    def __init__(self):
        self.pose = Pose()


class Twist:
    def __init__(self):
        self.linear = Vector3()
        self.angular = Vector3()


class TwistStamped:
    def __init__(self):
        self.twist = Twist()
