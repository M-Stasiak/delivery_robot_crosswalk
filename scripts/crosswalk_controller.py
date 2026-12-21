import math
from enum import Enum, auto


class State(Enum):
    WAIT_GREEN = auto()
    DRIVE = auto()
    STOP = auto()
    DONE = auto()


class CrosswalkController:
    def __init__(self, robot_motion, traffic_light, obstacle_detector):
        self.robot_motion = robot_motion
        self.traffic_light = traffic_light
        self.obstacle_detector = obstacle_detector

        self.state = State.WAIT_GREEN
        self.light = "UNKNOWN"
        self.duration = 0.0
        self.distance = float('nan')

    def update(self, goal_x, goal_y):
        self.light, self.duration = self.traffic_light.get_light()
        position = self.robot_motion.get_position()

        if position is None:
            self.distance = float('nan')
            self.robot_motion.stop()
            return False

        x, y, yaw = position
        self.distance = math.hypot(goal_x - x, goal_y - y)

        if self.distance <= 0.25:
            self.state = State.DONE
            self.robot_motion.stop()
            return True

        speed_limit = self.obstacle_detector.get_speed_limit()

        match self.state:

            case State.WAIT_GREEN:
                if self.light == "GREEN" and self.duration > 2.0 and speed_limit > 0.0:
                    self.state = State.DRIVE
                    self.robot_motion.drive(goal_x, goal_y, speed_limit)
                else:
                    self.robot_motion.stop()

            case State.DRIVE:
                self.robot_motion.drive(goal_x, goal_y, speed_limit)

            case State.STOP:
                self.robot_motion.stop()

        return False

    def get_feedback(self):
        return {
            "state": self.state.name,
            "light": self.light,
            "duration_sec": self.duration,
            "distance_to_goal": self.distance
        }