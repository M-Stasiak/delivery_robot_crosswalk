#!/usr/bin/env python3

import rclpy
import time
import math

from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import PoseStamped

from delivery_robot_crosswalk.action import Crosswalk
from traffic_light_detector import TrafficLightDetector
from crosswalk_controller import CrosswalkController
from robot_motion import RobotMotion
from obstacle_detector import ObstacleDetector
from vehicle_detector import VehicleDetector


class CrosswalkServer(Node):

    def __init__(self):
        super().__init__('crosswalk_server')

        self.traffic_light = TrafficLightDetector()
        self.robot_motion = RobotMotion(self)
        self.obstacle_detector = ObstacleDetector()
        self.vehicle_detector = VehicleDetector(self.robot_motion.tf_buffer)

        self.goal_x = None
        self.goal_y = None

        self.camera_subscription = self.create_subscription(
            Image, 
            '/camera/image_raw', 
            self.camera_callback, 
            qos_profile_sensor_data
        )

        self.goal_subscription = self.create_subscription(
            PoseStamped,
            '/crosswalk/goal',
            self.crosswalk_goal_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )

        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.action_server = ActionServer(
            self,
            Crosswalk,
            'crosswalk',
            self.execute_callback,
            cancel_callback=self.cancel_callback,
            callback_group=ReentrantCallbackGroup()
        )

        self.get_logger().info('Crosswalk server ready')

    def cancel_callback(self, goal_handle):
            return CancelResponse.ACCEPT

    def camera_callback(self, msg):
        self.traffic_light.update(msg)

    def scan_callback(self, msg):
        self.obstacle_detector.update(msg)
        self.vehicle_detector.update(msg)

    def crosswalk_goal_callback(self, msg):
        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y
        self.get_logger().info(f'Goal received: x={self.goal_x}, y={self.goal_y}')

    def execute_callback(self, goal_handle):
        timeout = goal_handle.request.timeout_sec

        feedback = Crosswalk.Feedback()
        result = Crosswalk.Result()
        controller = CrosswalkController(self.robot_motion, self.traffic_light, self.obstacle_detector, self.vehicle_detector)

        result.success = False

        if not math.isfinite(timeout) or timeout <= 0:
            goal_handle.abort()
            return result

        start = self.get_clock().now()

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.robot_motion.stop()
                goal_handle.canceled()
                return result

            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9

            if elapsed >= timeout:
                self.get_logger().warn('Timeout')
                self.robot_motion.stop()
                goal_handle.abort()
                return result

            if self.goal_x is None or self.goal_y is None:
                self.robot_motion.stop()
                self.get_logger().info('Waiting for goal...', throttle_duration_sec=1.0)
                time.sleep(0.1)
                continue


            finished = controller.update(self.goal_x, self.goal_y, elapsed)
            data = controller.get_feedback()

            feedback.state = data["state"]
            feedback.light = data["light"]
            feedback.duration_sec = float(data["duration_sec"])
            feedback.distance_to_goal = float(data["distance_to_goal"])
            feedback.vehicle_conflict = data["vehicle_conflict"]
            feedback.vehicle_data_valid = data["vehicle_data_valid"]
            goal_handle.publish_feedback(feedback)

            if finished:
                result.success = True
                goal_handle.succeed()
                return result

            time.sleep(0.1)

        return result



def main(args=None):

    rclpy.init(args=args)

    node = CrosswalkServer()

    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()