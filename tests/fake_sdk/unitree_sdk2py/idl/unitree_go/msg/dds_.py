from ...unitree_hg.msg.dds_ import IMUState_


class SportModeState_:
    def __init__(self):
        self.position = [0.0, 0.0, 0.73]
        self.imu_state = IMUState_()
