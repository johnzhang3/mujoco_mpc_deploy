"""RobotStateClient stub (sport_mode switch always succeeds in simulation)."""


class RobotStateClient:
    def SetTimeout(self, timeout):
        self.timeout = timeout

    def Init(self):
        return 0

    def ServiceSwitch(self, name, switch):
        return 0 if name else -1
