import math
import time


class ObstacleDetector:

    def __init__(self):
        self.latest = (None, None)

        self.stop_distance = 0.8
        self.slow_distance = 2.0
        self.half_width = 0.55

    def update(self, msg):
        distance = float('inf')

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r): continue
            if not msg.range_min <= r <= msg.range_max: continue

            angle = msg.angle_min + i * msg.angle_increment
            x = r * math.cos(angle)
            y = r * math.sin(angle)

            if x > 0 and abs(y) <= self.half_width: distance = min(distance, x)

        self.latest = (distance, time.monotonic())

    def get_distance(self):
        distance, update_time = self.latest

        if update_time is None or time.monotonic() - update_time > 1.0: return None

        return distance

    def get_speed_limit(self):
        distance = self.get_distance()

        if distance is None: return 0.0
        if distance <= self.stop_distance: return 0.0
        if distance >= self.slow_distance: return 1.0
        return (distance - self.stop_distance) / (self.slow_distance - self.stop_distance)