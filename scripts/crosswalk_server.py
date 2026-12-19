#!/usr/bin/env python3

import rclpy
import time
import math

from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse
from rclpy.qos import qos_profile_sensor_data
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import Image

from delivery_robot_crosswalk.action import Crosswalk
from traffic_light_detector import TrafficLightDetector


class CrosswalkServer(Node):

    def __init__(self):
        super().__init__('crosswalk_server')

        self.traffic_light = TrafficLightDetector()

        self.subscription = self.create_subscription(
            Image, 
            '/camera/image_raw', 
            self.camera_callback, 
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

    def camera_callback(self, msg):
        self.traffic_light.update(msg)
        light, duration = self.traffic_light.get_light()

    def cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        timeout = goal_handle.request.timeout_sec

        feedback = Crosswalk.Feedback()
        result = Crosswalk.Result()

        if not math.isfinite(timeout) or timeout <= 0:
            result.success = False
            goal_handle.abort()
            return result

        start = self.get_clock().now()

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                result.success = False
                goal_handle.canceled()
                return result

            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9

            if elapsed >= timeout:
                result.success = True
                goal_handle.succeed()
                return result

            light, duration = self.traffic_light.get_light()

            feedback.light = light
            feedback.duration_sec = float(duration)
            goal_handle.publish_feedback(feedback)

            time.sleep(0.2)

        result.success = False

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