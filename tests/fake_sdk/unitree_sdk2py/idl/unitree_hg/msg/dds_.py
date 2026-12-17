class MotorCmd_:
    def __init__(self):
        self.mode, self.q, self.dq, self.tau, self.kp, self.kd, self.reserve = 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0


class LowCmd_:
    def __init__(self):
        self.mode_pr, self.mode_machine = 0, 0
        self.motor_cmd = [MotorCmd_() for _ in range(35)]
        self.reserve = [0, 0, 0, 0]
        self.crc = 0


class MotorState_:
    def __init__(self):
        self.q, self.dq = 0.0, 0.0


class IMUState_:
    def __init__(self):
        self.rpy = [0.0, 0.0, 0.0]
        self.gyroscope = [0.0, 0.0, 0.0]


class LowState_:
    def __init__(self):
        self.mode_pr, self.mode_machine = 0, 5
        self.motor_state = [MotorState_() for _ in range(35)]
        self.imu_state = IMUState_()
        self.wireless_remote = [0] * 40
