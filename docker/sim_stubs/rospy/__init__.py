"""Minimal rospy stand-in: subscribers and publishers share the in-process bus."""
import sim_bus


def init_node(name, anonymous=False, **kwargs):
    return name


class Subscriber:
    def __init__(self, topic, msg_type, callback, queue_size=None):
        self.topic = topic
        self.msg_type = msg_type
        sim_bus.subscribe(topic, callback)


class Publisher:
    def __init__(self, topic, msg_type, queue_size=None):
        self.topic = topic
        self.msg_type = msg_type

    def publish(self, msg):
        sim_bus.publish(self.topic, msg)
