import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


FRONT_STOP = 0.80
DATA_TIMEOUT = 2.0


def nearest_distance(msg):
    values = []

    for distance in msg.ranges:
        if math.isinf(distance) and distance > 0:
            values.append(msg.range_max)
        elif (
            math.isfinite(distance)
            and msg.range_min <= distance <= msg.range_max
        ):
            values.append(distance)

    return min(values) if values else None


class PrintValue(Node):

    def __init__(self):
        super().__init__('print_value')

        self.cmd = None

        self.x = None
        self.y = None
        self.yaw = None

        self.front = None
        self.left = None
        self.right = None

        self.obstacle_info = 'Waiting for navigation data'

        self.last_update = {}

        # Receive movement commands
        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10
        )

        # Receive odometry
        self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # Receive front LiDAR
        self.create_subscription(
            LaserScan,
            '/scan',
            self.front_callback,
            qos_profile_sensor_data
        )

        # Receive left sonar
        self.create_subscription(
            LaserScan,
            '/sonar_left',
            self.left_callback,
            qos_profile_sensor_data
        )

        # Receive right sonar
        self.create_subscription(
            LaserScan,
            '/sonar_right',
            self.right_callback,
            qos_profile_sensor_data
        )

        # Receive navigation information
        self.create_subscription(
            String,
            '/obstacle_info',
            self.info_callback,
            10
        )

        # Print robot status every second
        self.create_timer(1.0, self.print_data)

        self.get_logger().info(
            'Mecanum robot monitoring started'
        )

    def mark_updated(self, name):
        self.last_update[name] = time.monotonic()

    def is_fresh(self, name):
        stamp = self.last_update.get(name)

        return (
            stamp is not None
            and time.monotonic() - stamp <= DATA_TIMEOUT
        )

    # -------------------------------------------
    # CALLBACKS
    # -------------------------------------------

    def cmd_callback(self, msg):
        self.cmd = msg
        self.mark_updated('cmd')

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        self.mark_updated('odom')

    def front_callback(self, msg):
        self.front = nearest_distance(msg)
        self.mark_updated('front')

    def left_callback(self, msg):
        self.left = nearest_distance(msg)
        self.mark_updated('left')

    def right_callback(self, msg):
        self.right = nearest_distance(msg)
        self.mark_updated('right')

    def info_callback(self, msg):
        self.obstacle_info = msg.data
        self.mark_updated('info')

    # -------------------------------------------
    # FORMATTING
    # -------------------------------------------

    def show_distance(self, value, name):
        if not self.is_fresh(name):
            return 'N/A (no recent data)'

        if value is None:
            return 'N/A'

        return f'{value:.2f} m'

    # -------------------------------------------
    # PRINT ROBOT STATUS
    # -------------------------------------------

    def print_data(self):

        if self.cmd is None or not self.is_fresh('cmd'):
            forward = 0.0
            sideways = 0.0
            turning = 0.0
        else:
            forward = self.cmd.linear.x
            sideways = self.cmd.linear.y
            turning = self.cmd.angular.z

        if self.x is None or not self.is_fresh('odom'):
            position = 'Waiting for odometry'
            heading = 'N/A'
        else:
            position = f'X={self.x:.2f}, Y={self.y:.2f}'
            heading = f'{math.degrees(self.yaw):.1f} degrees'

        if not self.is_fresh('front') or self.front is None:
            obstacle = 'UNKNOWN'
        elif self.front <= FRONT_STOP:
            obstacle = 'YES'
        else:
            obstacle = 'NO'

        if self.is_fresh('info'):
            navigation = self.obstacle_info
        else:
            navigation = 'Waiting for navigation data'

        self.get_logger().info(
            '\n========== MECANUM ROBOT STATUS =========='
            f'\nForward command: {forward:.2f} m/s'
            f'\nSideways command: {sideways:.2f} m/s'
            f'\nAngular command: {turning:.2f} rad/s'
            f'\nOdometry position: {position}'
            f'\nHeading: {heading}'
            f'\nFront LiDAR: {self.show_distance(self.front, "front")}'
            f'\nLeft sonar: {self.show_distance(self.left, "left")}'
            f'\nRight sonar: {self.show_distance(self.right, "right")}'
            f'\nObstacle detected: {obstacle}'
            f'\nNavigation: {navigation}'
            '\n=========================================='
        )


def main(args=None):
    rclpy.init(args=args)

    node = PrintValue()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
