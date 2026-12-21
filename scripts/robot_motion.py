import math

from geometry_msgs.msg import Twist
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException


class RobotMotion:

    def __init__(self, node):
        self.node = node

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.cmd_vel = node.create_publisher(Twist, '/cmd_vel', 10)

    def get_position(self):
        try: transform = self.tf_buffer.lookup_transform('world', 'base_footprint', Time())
        except TransformException: return None

        position = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        return position.x, position.y, yaw

    def drive(self, goal_x, goal_y, speed_limit=1.6):

        position = self.get_position()

        if position is None or speed_limit <= 0.0:
            self.stop()
            return

        x, y, yaw = position
        distance = math.hypot(goal_x - x, goal_y - y)

        desired_yaw = math.atan2(goal_y - y, goal_x - x)
        error = desired_yaw - yaw
        error = math.atan2(math.sin(error), math.cos(error))

        cmd = Twist()
        cmd.angular.z = max(-1.0, min(1.0, error))
        cmd.linear.x = min(1.0, 0.5 * distance, speed_limit) if abs(error) < 0.3 else 0.0

        self.cmd_vel.publish(cmd)

    def stop(self):
        self.cmd_vel.publish(Twist())