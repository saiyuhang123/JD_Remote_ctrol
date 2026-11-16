import time

import numpy as np


class TargetState:
    def __init__(self, clock=time.time):
        self._clock = clock
        self.clear()

    def clear(self):
        self.position = None
        self.quaternion = None
        self.received_at = 0.0

    def update(self, position, quaternion, received_at=None):
        self.position = np.asarray(position, dtype=float).copy()
        self.quaternion = tuple(quaternion) if quaternion is not None else None
        self.received_at = self._clock() if received_at is None else received_at

    def fresh_position(self, max_age, now=None):
        if self.position is None:
            return None
        now = self._clock() if now is None else now
        if now - self.received_at > max_age:
            return None
        return self.position.copy()
