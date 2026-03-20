#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data


class LidarTimeFix(Node):

    def __init__(self):
        super().__init__("lidar_time_fix_node")

        self.declare_parameter("input_topic", "/lidar_points")
        self.declare_parameter("output_topic", "/lidar_points_ros_time")

        in_topic = self.get_parameter("input_topic").value
        out_topic = self.get_parameter("output_topic").value

        self.sub = self.create_subscription(
            PointCloud2,
            in_topic,
            self.callback,
            qos_profile_sensor_data
        )

        self.pub = self.create_publisher(
            PointCloud2,
            out_topic,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f"LidarTimeFix started: {in_topic} -> {out_topic}"
        )

    def callback(self, msg: PointCloud2):
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = LidarTimeFix()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()