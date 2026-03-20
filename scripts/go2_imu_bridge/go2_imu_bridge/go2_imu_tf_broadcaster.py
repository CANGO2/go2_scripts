import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


def quat_multiply(q1, q2):
    """
    q1, q2: (x, y, z, w) 형식의 쿼터니언
    q = q1 * q2 반환 (x, y, z, w)
    """
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2

    x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
    y = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2
    z = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
    w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2

    return (x, y, z, w)


def quat_from_axis_angle(axis, angle_rad):
    """
    axis: (ax, ay, az), 단위벡터
    angle_rad: 회전 각도 [rad]
    return: (x, y, z, w)
    """
    ax, ay, az = axis
    half = angle_rad * 0.5
    s = math.sin(half)
    c = math.cos(half)
    return (ax * s, ay * s, az * s, c)


def quat_normalize(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    return (x / n, y / n, z / n, w / n)


def quat_dot(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return x1 * x2 + y1 * y2 + z1 * z2 + w1 * w2


def quat_lerp(q_prev, q_new, alpha):
    """
    q_smooth = normalize( alpha * q_prev + (1-alpha) * q_new )
    alpha가 1에 가까울수록 이전 값에 더 붙잡아 둠 (부드럽지만 느림)
    """
    x1, y1, z1, w1 = q_prev
    x2, y2, z2, w2 = q_new
    x = alpha * x1 + (1.0 - alpha) * x2
    y = alpha * y1 + (1.0 - alpha) * y2
    z = alpha * z1 + (1.0 - alpha) * z2
    w = alpha * w1 + (1.0 - alpha) * w2
    return quat_normalize((x, y, z, w))


class Go2ImuTfBroadcaster(Node):
    def __init__(self):
        super().__init__('go2_imu_tf_broadcaster')

        # TF 브로드캐스터
        self.tf_broadcaster = TransformBroadcaster(self)

        # /go2/body_imu 구독
        self.subscription = self.create_subscription(
            Imu,
            '/go2/body_imu',   # go2_imu_bridge가 퍼블리시하는 IMU 토픽
            self.imu_callback,
            10
        )

        # TF 프레임 이름
        self.parent_frame = 'map'
        self.child_frame = 'go2_body_imu'

        # 👉 추가 회전 없이 IMU 쿼터니언을 그대로 사용
        # (0,0,0,1) = 단위 쿼터니언
        self.fix_quat = (0.0, 0.0, 0.0, 1.0)

        # 이전 쿼터니언 (sign flip 방지 + smoothing 용)
        self.prev_quat = None
        # smoothing 계수 (0.0이면 필터 X, 0.9면 상당히 부드러움)
        self.smooth_alpha = 0.9

        self.get_logger().info(
            f'Subscribing /go2/body_imu → TF {self.parent_frame} -> {self.child_frame} '
            f'(no extra rotation, smoothing alpha={self.smooth_alpha})'
        )

    def imu_callback(self, imu_msg: Imu):
        # IMU에서 읽은 쿼터니언
        q_imu = (
            imu_msg.orientation.x,
            imu_msg.orientation.y,
            imu_msg.orientation.z,
            imu_msg.orientation.w,
        )

        # 고정 회전 보정 적용 (현재는 단위 쿼터니언이라 실제로는 그대로임)
        q_ros_raw = quat_multiply(self.fix_quat, q_imu)
        q_ros_raw = quat_normalize(q_ros_raw)

        # 이전 쿼터니언과 부호 일관성 맞추기 (sign flip 방지)
        if self.prev_quat is not None:
            dot = quat_dot(self.prev_quat, q_ros_raw)
            if dot < 0.0:
                q_ros_raw = (
                    -q_ros_raw[0],
                    -q_ros_raw[1],
                    -q_ros_raw[2],
                    -q_ros_raw[3],
                )

            # 간단한 로우패스 필터로 jitter 완화
            q_ros = quat_lerp(self.prev_quat, q_ros_raw, self.smooth_alpha)
        else:
            q_ros = q_ros_raw

        # 다음 콜백을 위해 저장
        self.prev_quat = q_ros

        # TF 메시지 구성
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.parent_frame
        t.child_frame_id = self.child_frame

        # 위치는 일단 (0,0,0) 고정 – 나중에 IMU 실제 위치 알면 수정
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0

        t.transform.rotation.x = q_ros[0]
        t.transform.rotation.y = q_ros[1]
        t.transform.rotation.z = q_ros[2]
        t.transform.rotation.w = q_ros[3]

        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = Go2ImuTfBroadcaster()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()

