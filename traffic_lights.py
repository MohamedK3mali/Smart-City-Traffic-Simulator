import random


class TrafficLight:
    PHASES = [
        ("GREEN", "RED", 6.0),
        ("YELLOW", "RED", 1.8),
        ("RED", "RED", 1.2),
        ("RED", "GREEN", 6.0),
        ("RED", "YELLOW", 1.8),
        ("RED", "RED", 1.2),
    ]

    def __init__(self, inter_name):
        self.inter_name = inter_name
        self.phase_idx = random.choice([0, 3])
        self.timer = random.uniform(0, 4.0)
        self.manual = False

    def update(self, dt):
        if self.manual:
            return
        self.timer += dt
        if self.timer >= self.PHASES[self.phase_idx][2]:
            self.timer = 0.0
            self.phase_idx = (self.phase_idx + 1) % len(self.PHASES)

    def get_state(self, axis):
        ns_state, ew_state, _ = self.PHASES[self.phase_idx]
        return ns_state if axis == "NS" else ew_state

    def set_manual_green(self, axis):
        current_state = self.get_state(axis)
        if current_state == "GREEN" and self.manual:
            target_idx = 3 if axis == "NS" else 0
        else:
            target_idx = 0 if axis == "NS" else 3
        self.phase_idx = target_idx
        self.timer = 0.0
        self.manual = True

    def flip_axis(self):
        self.phase_idx = 3 if self.phase_idx in (0, 1, 2) else 0
        self.timer = 0.0

    def release_manual(self):
        self.manual = False
        self.timer = 0.0

    def force_green(self, axis):
        if self.manual:
            return
        target_idx = 0 if axis == "NS" else 3
        if self.phase_idx != target_idx:
            self.phase_idx = target_idx
            self.timer = 0.0
        elif self.timer > 4.0:
            self.timer = 2.5