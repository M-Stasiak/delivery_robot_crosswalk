import math
import time


class ObstacleDetector:

    def __init__(self):
        self.latest = (None, None)

        self.stop_distance = 0.8
        self.slow_distance = 2.0
        self.half_width = 0.55

    def update(self, msg):
        points = []

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r): continue
            if not msg.range_min <= r <= msg.range_max: continue

            angle = msg.angle_min + i * msg.angle_increment
            x = r * math.cos(angle)
            y = r * math.sin(angle)

            points.append((x, y))

        valid_scan = bool(points) or any(r == float('inf') for r in msg.ranges)
        self.latest = (points if valid_scan else None, time.monotonic())

    def get_distance(self, direction=0.0):
        points, update_time = self.latest

        if points is None or update_time is None or time.monotonic() - update_time > 1.0: return None

        distance = float('inf')

        for x, y in points:
            forward = x * math.cos(direction) + y * math.sin(direction)
            lateral = -x * math.sin(direction) + y * math.cos(direction)
            if forward > 0 and abs(lateral) <= self.half_width: distance = min(distance, forward)

        return distance

    def get_speed_limit(self, direction=0.0):
        distance = self.get_distance(direction)

        if distance is None: return 0.0
        return max(0.0, (distance - self.stop_distance) / (self.slow_distance - self.stop_distance))