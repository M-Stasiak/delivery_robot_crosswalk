import math
import time

from rclpy.time import Time
from tf2_ros import TransformException


class VehicleDetector:

    def __init__(self, tf_buffer):
        self.tf_buffer = tf_buffer

        self.previous = []
        self.previous_stamp = None
        self.latest = (None, None)

        self.cluster_gap = 0.7
        self.min_vehicle_width = 0.8
        self.min_moving_speed = 0.5
        self.warning_time = 7.0

    def get_clusters(self, points):
        clusters = []
        cluster = []

        for point in points:
            if point is None:
                if cluster: clusters.append(cluster)
                cluster = []
                continue

            if cluster:
                previous = cluster[-1]
                distance = math.hypot(point[0] - previous[0], point[1] - previous[1])

                if distance > self.cluster_gap or point[2] != previous[2]:
                    clusters.append(cluster)
                    cluster = []

            cluster.append(point)

        if cluster: clusters.append(cluster)

        return clusters

    def update(self, msg):

        try:
            transform = self.tf_buffer.lookup_transform('world', msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except TransformException:
            return

        position = transform.transform.translation
        q = transform.transform.rotation

        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        points = []

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or not msg.range_min <= r <= msg.range_max:
                points.append(None)
                continue

            angle = msg.angle_min + i * msg.angle_increment + yaw

            x = position.x + r * math.cos(angle)
            y = position.y + r * math.sin(angle)

            if -3.5 < y < 3.5:
                direction = 1 if y < 0 else -1
                points.append((x, y, direction))
            else:
                points.append(None)

        clusters = self.get_clusters(points)
        vehicles = []

        for cluster in clusters:
            if len(cluster) < 3: continue
            xs = [p[0] for p in cluster]
            if max(xs) - min(xs) < self.min_vehicle_width: continue

            direction = cluster[0][2]
            projected = [direction * x for x in xs]

            vehicles.append({
                "direction": direction,
                "front": max(projected),
                "rear": min(projected),
                "speed": None
            })

        stamp = (msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9)
        self.track_vehicles(vehicles, stamp)
        self.previous = vehicles
        self.previous_stamp = stamp

        valid_scan = any(msg.range_min <= r <= msg.range_max or r == float('inf') for r in msg.ranges)
        self.latest = (vehicles if valid_scan else None, time.monotonic())

    def track_vehicles(self, vehicles, stamp):

        if self.previous_stamp is None: return
        dt = stamp - self.previous_stamp
        if not 0.0 < dt <= 1.0: return

        used = set()
        for vehicle in vehicles:
            candidates = []

            for i, previous in enumerate(self.previous):
                if i in used: continue
                if previous["direction"] != vehicle["direction"]: continue
                distance = abs(vehicle["front"] - previous["front"])
                if distance <= 0.6 + 16.0 * dt: candidates.append((distance, i))

            if not candidates: continue

            _, index = min(candidates)
            previous = self.previous[index]
            used.add(index)

            speed = (vehicle["front"] - previous["front"]) / dt

            if previous["speed"] is not None: speed = 0.5 * speed + 0.5 * previous["speed"]
            vehicle["speed"] = speed

    def get_vehicles(self):
        vehicles, update_time = self.latest

        if update_time is None or time.monotonic() - update_time > 1.0: return None

        return vehicles

    def get_conflicts(self):

        vehicles = self.get_vehicles()

        if vehicles is None: return None

        conflicts = []

        for vehicle in vehicles:
            front = vehicle["front"]
            rear = vehicle["rear"]
            speed = vehicle["speed"]

            if front >= -2.0 and rear <= 2.0:
                conflicts.append(vehicle)
                continue

            if front < -2.0:
                distance = -2.0 - front

                if speed is None:
                    if distance <= 5.0: conflicts.append(vehicle)

                elif speed > self.min_moving_speed:
                    time_to_crosswalk = distance / speed
                    if time_to_crosswalk <= self.warning_time: conflicts.append(vehicle)

        return conflicts