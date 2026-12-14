"""In-process replacement for the DDS channels of unitree_sdk2py."""
import sim_bus


def ChannelFactoryInitialize(domain_id=0, network_interface=None):
    return (domain_id, network_interface)


class ChannelPublisher:
    def __init__(self, name, msg_type):
        self.name = name
        self.msg_type = msg_type

    def Init(self):
        return True

    def Write(self, msg, timeout=None):
        sim_bus.publish(self.name, msg)
        return True


class ChannelSubscriber:
    def __init__(self, name, msg_type):
        self.name = name
        self.msg_type = msg_type

    def Init(self, handler=None, queue_len=0):
        if handler is not None:
            sim_bus.subscribe(self.name, handler)
        return queue_len
