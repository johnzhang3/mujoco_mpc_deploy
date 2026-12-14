"""In-process topic bus shared by the unitree_sdk2py and rospy stubs."""
from collections import defaultdict

_HANDLERS = defaultdict(list)


def subscribe(topic, handler):
    _HANDLERS[topic].append(handler)


def publish(topic, msg):
    for handler in list(_HANDLERS[topic]):
        handler(msg)
