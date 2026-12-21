import math
from enum import Enum, auto


class State(Enum):
    WAIT_GREEN = auto()
    DRIVE = auto()
    WAIT_OBSTACLE = auto()
    AVOID_OBSTACLE = auto()
    WAIT_VEHICLE = auto()
    CLEAR_LANE = auto()
    STOP = auto()
    DONE = auto()

class VehicleDecision(Enum):
    NORMAL = auto()
    WAIT = auto()
    CLEAR_LANE = auto()


class CrosswalkController:
    def __init__(self, robot_motion, traffic_light, obstacle_detector, vehicle_detector):
        self.robot_motion = robot_motion
        self.traffic_light = traffic_light
        self.obstacle_detector = obstacle_detector
        self.vehicle_detector = vehicle_detector

        self.state = State.WAIT_GREEN
        self.light = "UNKNOWN"
        self.duration = 0.0
        self.distance = float('nan')
        self.entered_road = False

        self.obstacle_wait_start = None
        self.obstacle_wait_timeout = 2.0

        self.avoid_waypoints = []
        self.avoid_offset = 1.0
        self.avoid_speed = 0.6

        self.vehicle_conflict = False
        self.vehicle_data_valid = False

    def update(self, goal_x, goal_y, elapsed):
        self.light, self.duration = self.traffic_light.get_light()
        position = self.robot_motion.get_position()
        conflicts = self.vehicle_detector.get_conflicts()

        self.vehicle_data_valid = conflicts is not None
        self.vehicle_conflict = conflicts is None or bool(conflicts)

        if position is None:
            self.distance = float('nan')
            self.robot_motion.stop()
            return False

        x, y, yaw = position
        self.distance = math.hypot(goal_x - x, goal_y - y)

        if y >= -3.86: self.entered_road = True

        if self.distance <= 0.25:
            self.state = State.DONE
            self.robot_motion.stop()
            return True

        speed_limit = self.obstacle_detector.get_speed_limit()

        conflicts = self.vehicle_detector.get_conflicts()

        self.vehicle_data_valid = conflicts is not None
        self.vehicle_conflict = conflicts is None or bool(conflicts)

        vehicle_decision = self.get_vehicle_decision(y, conflicts)

        if self.state != State.WAIT_GREEN:

            if vehicle_decision == VehicleDecision.WAIT:
                self.state = State.WAIT_VEHICLE

            elif vehicle_decision == VehicleDecision.CLEAR_LANE:
                self.state = State.CLEAR_LANE
                self.avoid_waypoints.clear()

            elif self.state in (State.WAIT_VEHICLE, State.CLEAR_LANE):

                self.avoid_waypoints.clear()
                self.obstacle_wait_start = None

                if y + 0.45 < -3.5:
                    self.state = State.WAIT_GREEN
                else:
                    self.state = State.DRIVE

        match self.state:

            case State.WAIT_GREEN:
                if self.light == "GREEN" and self.duration > 2.0 and not self.vehicle_conflict:
                    self.state = State.DRIVE
                else:
                    self.robot_motion.stop()

            case State.DRIVE:
                if speed_limit <= 0.0:
                    self.robot_motion.stop()
                    obstacle_distance = self.obstacle_detector.get_distance()

                    if obstacle_distance is not None:
                        self.state = State.WAIT_OBSTACLE
                        self.obstacle_wait_start = elapsed

                else:
                    self.robot_motion.drive(goal_x, goal_y, speed_limit)

            case State.WAIT_OBSTACLE:
                self.robot_motion.stop()
                obstacle_distance = self.obstacle_detector.get_distance()

                if obstacle_distance is None:
                    self.obstacle_wait_start = elapsed

                elif speed_limit > 0.0:
                    self.state = State.DRIVE
                    self.obstacle_wait_start = None

                elif elapsed - self.obstacle_wait_start >= self.obstacle_wait_timeout:
                    self.avoid_waypoints.clear()
                    self.state = State.AVOID_OBSTACLE

            case State.AVOID_OBSTACLE:
                if self.avoid_obstacle(goal_x, goal_y):
                    self.state = State.DRIVE

            case State.WAIT_VEHICLE:
                self.robot_motion.stop()

            case State.CLEAR_LANE:
                direction = math.pi / 2 - yaw
                speed_limit = self.obstacle_detector.get_speed_limit(direction)
                self.robot_motion.drive(x, goal_y, speed_limit)

            case State.STOP:
                self.robot_motion.stop()

        return False

    def plan_avoidance(self, goal_y):
        position = self.robot_motion.get_position()

        if position is None: return False

        x, y, yaw = position
        obstacle_distance = self.obstacle_detector.get_distance()
        if obstacle_distance is None or not math.isfinite(obstacle_distance): return False

        forward_y = y + max(1.8, obstacle_distance + 1.0)
        if forward_y >= goal_y - 0.25:return False

        candidates = []

        for offset in [-self.avoid_offset, self.avoid_offset]:
            side_x = x + offset

            if abs(side_x) > 1.35: continue

            direction = math.atan2(0.0, offset) - yaw
            clearance = self.obstacle_detector.get_distance(direction)
            if clearance is not None and clearance > abs(offset) + 0.5: candidates.append((clearance, side_x))

        if not candidates: return False

        _, side_x = max(candidates)

        self.avoid_waypoints = [
            (side_x, y),
            (side_x, forward_y),
            (x, forward_y)
        ]

        return True

    def avoid_obstacle(self, goal_x, goal_y):
        if not self.avoid_waypoints:
            distance = self.obstacle_detector.get_distance()

            if distance is not None:
                if distance > self.obstacle_detector.stop_distance: return True

            if not self.plan_avoidance(goal_y):
                self.robot_motion.stop()
                return False

        position = self.robot_motion.get_position()

        if position is None:
            self.robot_motion.stop()
            return False

        x, y, yaw = position
        waypoint_x, waypoint_y = self.avoid_waypoints[0]
        distance = math.hypot(waypoint_x - x, waypoint_y - y)

        if distance <= 0.2:
            self.avoid_waypoints.pop(0)
            self.robot_motion.stop()

            return not self.avoid_waypoints

        direction = math.atan2(waypoint_y - y, waypoint_x - x) - yaw
        speed_limit = self.obstacle_detector.get_speed_limit(direction)
        self.robot_motion.drive(waypoint_x, waypoint_y, min(self.avoid_speed, speed_limit))

        return False

    def get_vehicle_decision(self, y, conflicts):
        robot_margin = 0.45
        front = y + robot_margin
        rear = y - robot_margin

        if rear >= 3.5: return VehicleDecision.NORMAL

        on_first_lane = front >= -3.5 and rear < 0.0
        on_second_lane = front >= 0.0 and rear < 3.5

        if conflicts is None:
            if on_first_lane or on_second_lane: return VehicleDecision.CLEAR_LANE
            return VehicleDecision.WAIT

        first_lane_conflict = any(vehicle["direction"] == 1 for vehicle in conflicts)
        second_lane_conflict = any(vehicle["direction"] == -1 for vehicle in conflicts)
        if ((on_first_lane and first_lane_conflict) or (on_second_lane and second_lane_conflict)): return VehicleDecision.CLEAR_LANE

        if front < -3.5:
            if first_lane_conflict or second_lane_conflict: return VehicleDecision.WAIT

        if front < 0.0 and second_lane_conflict: return VehicleDecision.WAIT

        return VehicleDecision.NORMAL

    def get_feedback(self):
        return {
            "state": self.state.name,
            "light": self.light,
            "duration_sec": self.duration,
            "distance_to_goal": self.distance,
            "vehicle_conflict": self.vehicle_conflict,
            "vehicle_data_valid": self.vehicle_data_valid
        }