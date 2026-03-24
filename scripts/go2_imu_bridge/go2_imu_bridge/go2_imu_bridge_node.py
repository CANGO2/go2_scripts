#!/usr/bin/env python3
"""
IMU 데이터:  /lf/lowstate  (Go2 body IMU)
타임스탬프:  /utlidar/imu  (Unix epoch) → Hesai 기준으로 오프셋 변환
출력:        /go2/body_imu
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2
from unitree_go.msg import LowState


class Go2ImuBridge(Node):

    def __init__(self) -> None:
        super().__init__("go2_imu_bridge_node")

        self.declare_parameter("imu_frame_id", "go2_body_imu")
        self.frame_id = (
            self.get_parameter("imu_frame_id").get_parameter_value().string_value
            or "go2_body_imu"
        )

        self._offset_ns: int | None = None
        self._lidar_stamp_ns: int | None = None
        self._utlidar_stamp_ns: int | None = None
        self._latest_low: LowState | None = None

        # /lf/lowstate → IMU 데이터 소스
        self.sub_low = self.create_subscription(
            LowState, "/lf/lowstate", self._cb_lowstate, 10
        )

        # /utlidar/imu → 타임스탬프 소스
        self.sub_utlidar = self.create_subscription(
            Imu, "/utlidar/imu", self._cb_utlidar, 10
        )

        # /lidar_points → 오프셋 계산용 (한 번만 사용)
        self.sub_pc = self.create_subscription(
            PointCloud2, "/lidar_points", self._cb_lidar, 1
        )

        self.pub = self.create_publisher(Imu, "/go2/body_imu", 10)

        self.get_logger().info(
            f"Go2 IMU bridge started.\n"
            f"  IMU data:  /lf/lowstate\n"
            f"  Timestamp: /utlidar/imu → Hesai 기준 변환\n"
            f"  Output:    /go2/body_imu (frame='{self.frame_id}')\n"
            f"  오프셋 계산 중... /lidar_points 수신 대기"
        )

    def _cb_lidar(self, msg: PointCloud2) -> None:
        if self._offset_ns is not None:
            return
        self._lidar_stamp_ns = (
            msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        )
        self._try_calc_offset()
        self.destroy_subscription(self.sub_pc)
        self.get_logger().info(
            f"callback_lidar.\n"
        )

    def _cb_utlidar(self, msg: Imu) -> None:
        self._utlidar_stamp_ns = (
            msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        )
        if self._offset_ns is None:
            self._try_calc_offset()
            return
        # 오프셋 준비 완료 → 퍼블리시
        if self._latest_low is not None:
            self._publish(self._utlidar_stamp_ns, self._latest_low)

    def _cb_lowstate(self, msg: LowState) -> None:
        self._latest_low = msg


    def _try_calc_offset(self) -> None:
        if self._lidar_stamp_ns is None or self._utlidar_stamp_ns is None:
            return
        self._offset_ns = self._utlidar_stamp_ns - self._lidar_stamp_ns
        self.get_logger().info(
            f"오프셋 계산 완료!\n"
            f"  utlidar: {self._utlidar_stamp_ns / 1e9:.3f} sec\n"
            f"  lidar:   {self._lidar_stamp_ns / 1e9:.3f} sec\n"
            f"  offset:  {self._offset_ns / 1e9:.3f} sec "
            f"(약 {self._offset_ns // (3600*24*365*10**9)} 년)"
        )
        self.get_logger().info(
            f"_try_calc_offset.\n"
        )

    def _publish(self, utlidar_ns: int, low: LowState) -> None:
        imu_state = low.imu_state
        q    = imu_state.quaternion
        gyro = imu_state.gyroscope
        acc  = imu_state.accelerometer

        out = Imu()
        out.header.frame_id = self.frame_id

        # utlidar 타임스탬프 → Hesai 기준 변환
        converted_ns = utlidar_ns - self._offset_ns
        out.header.stamp.sec     = int(converted_ns // 10**9)
        out.header.stamp.nanosec = int(converted_ns % 10**9)

        if len(q) == 4:
            out.orientation.w = float(q[0])
            out.orientation.x = float(q[1])
            out.orientation.y = float(q[2])
            out.orientation.z = float(q[3])

        if len(gyro) == 3:
            out.angular_velocity.x = float(gyro[0])
            out.angular_velocity.y = float(gyro[1])
            out.angular_velocity.z = float(gyro[2])

        if len(acc) == 3:
            out.linear_acceleration.x = float(acc[0])
            out.linear_acceleration.y = float(acc[1])
            out.linear_acceleration.z = float(acc[2])

        out.orientation_covariance[0] = -1.0
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Go2ImuBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
