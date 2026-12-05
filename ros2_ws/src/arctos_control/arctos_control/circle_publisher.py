"""
Test target for the carrot controller: a pose that moves in a circle in the
XY plane of the planning frame, at constant height and orientation.

The target first holds still at the start of the circle, so the arm has time
to plan and get there, and only then starts moving.
"""
import math

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node


class CirclePublisher(Node):

    def __init__(self):
        super().__init__('circle_publisher')

        self.frame = self.declare_parameter('frame', 'world').value
        # Placeholders: set the real center and orientation from the launch
        # file, using the pose that tf2_echo reports for a reachable position
        self.center = self.declare_parameter('center', [0.3, 0.0, 0.4]).value
        # Orientation held along the whole path, as a quaternion [x, y, z, w]
        self.orientation = self.declare_parameter('orientation', [0.0, 0.0, 0.0, 1.0]).value
        self.radius = self.declare_parameter('radius', 0.08).value
        # How fast the target moves along the circle, in m/s. Keep it below
        # what the arm can follow (Servo's linear speed cap)
        self.speed = self.declare_parameter('speed', 0.03).value
        # Seconds to sit at the start of the circle before moving
        self.hold_time = self.declare_parameter('hold_time', 15.0).value
        rate = self.declare_parameter('rate', 20.0).value

        # Speed along a circle is radius * angular speed
        self.omega = self.speed / self.radius
        self.start = None

        self.pub = self.create_publisher(PoseStamped, 'desired_pose', 10)
        self.create_timer(1.0 / rate, self.publish)
        self.get_logger().info(
            f'Circle of radius {self.radius:.2f} m, one lap every '
            f'{2 * math.pi / self.omega:.1f} s, holding for {self.hold_time:.0f} s first')

    def publish(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return  # simulation clock not received yet
        if self.start is None:
            self.start = now
        elapsed = (now - self.start).nanoseconds * 1e-9
        phase = self.omega * max(0.0, elapsed - self.hold_time)

        msg = PoseStamped()
        msg.header.frame_id = self.frame
        msg.header.stamp = now.to_msg()
        msg.pose.position.x = self.center[0] + self.radius * math.cos(phase)
        msg.pose.position.y = self.center[1] + self.radius * math.sin(phase)
        msg.pose.position.z = self.center[2]
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = self.orientation
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = CirclePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()