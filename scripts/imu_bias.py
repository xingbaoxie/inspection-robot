"""Estimate residual gyro bias only at rest, before the vendor attitude filter."""
from collections import deque
import math


class StationaryBias:
    def __init__(self):
        self.bias = (0.0, 0.0, 0.0)
        self.window = deque()
        self.stopped_since = self.last_odom = None

    def odom(self, stamp, vx, vy, wz):
        # ROSOrin odom_raw mirrors drive commands. Zero is necessary, not sufficient.
        if self.last_odom is None or not 0 < stamp - self.last_odom <= 0.15:
            self.stopped_since = None
            self.window.clear()
        self.last_odom = stamp
        if (vx, vy, wz) != (0.0, 0.0, 0.0):
            self.stopped_since = None
            self.window.clear()
        elif self.stopped_since is None:
            self.stopped_since = stamp

    def correct(self, stamp, accel, gyro):
        quiet = (self.stopped_since is not None and stamp - self.stopped_since >= 0.5
                 and abs(stamp - self.last_odom) <= 0.10
                 and abs(math.hypot(*accel) - 9.81) < 0.25
                 and math.hypot(*gyro) < 0.04 and abs(gyro[2]) < 0.005)
        if not quiet or (self.window and not 0 < stamp - self.window[-1][0] <= 0.10):
            self.window.clear()
        if quiet:
            self.window.append((stamp, gyro))
            while stamp - self.window[0][0] > 2.0:
                self.window.popleft()
        steady = len(self.window) >= 30 and stamp - self.window[0][0] >= 1.0
        if steady:
            self.bias = tuple(sum(v[i] for _, v in self.window) / len(self.window)
                              for i in range(3))
        return tuple(v - b for v, b in zip(gyro, self.bias)), steady


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Bool

    rclpy.init()
    node = rclpy.create_node('rosorin_imu_bias')
    estimate = StationaryBias()
    output = node.create_publisher(Imu, 'imu_bias_corrected', 5)
    state = node.create_publisher(Bool, 'imu/steady_state', 5)

    def stamp(msg):
        t = msg.header.stamp
        return t.sec + t.nanosec * 1e-9

    def on_odom(msg):
        v = msg.twist.twist
        estimate.odom(stamp(msg), v.linear.x, v.linear.y, v.angular.z)

    def on_imu(msg):
        a, w = msg.linear_acceleration, msg.angular_velocity
        rate, steady = estimate.correct(stamp(msg), (a.x, a.y, a.z), (w.x, w.y, w.z))
        w.x, w.y, w.z = rate
        output.publish(msg)
        state.publish(Bool(data=steady))

    node.create_subscription(Odometry, 'odom_raw', on_odom, 5)
    node.create_subscription(Imu, 'imu_corrected', on_imu, 5)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
