"""Plain-Python versions of the Go2 low-level DDS messages (fields used by go2interface)."""


class MotorCmd_:
    def __init__(self):
        self.mode = 0
        self.q = 0.0
        self.dq = 0.0
        self.tau = 0.0
        self.kp = 0.0
        self.kd = 0.0


class MotorState_:
    def __init__(self):
        self.mode = 0
        self.q = 0.0
        self.dq = 0.0
        self.ddq = 0.0
        self.tau_est = 0.0


class LowCmd_:
    def __init__(self):
        self.head = [0, 0]
        self.level_flag = 0
        self.gpio = 0
        self.motor_cmd = [MotorCmd_() for _ in range(20)]
        self.crc = 0


class LowState_:
    def __init__(self):
        self.motor_state = [MotorState_() for _ in range(20)]
        self.tick = 0
