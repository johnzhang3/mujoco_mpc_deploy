"""Lock-step RecurrentThread: the simulator calls Tick() once per interval."""


class RecurrentThread:
    def __init__(self, interval=0.002, target=None, name=None, args=(), kwargs=None):
        self.interval = interval
        self.target = target
        self.name = name
        self.args = args
        self.kwargs = kwargs or {}
        self.started = False

    def Start(self):
        self.started = True

    def Tick(self):
        if self.started and self.target is not None:
            self.target(*self.args, **self.kwargs)

    def Wait(self, timeout=None):
        return timeout
