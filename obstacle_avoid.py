import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


# --------------------------------------------------
# ROBOT AND WORLD SETTINGS
# --------------------------------------------------

START_X = -5.5
START_Y = -5.5

GOAL_X = 1.5
GOAL_Y = 5.5

GOAL_TOLERANCE = 0.30

FORWARD_SPEED = 0.20
SIDEWAYS_SPEED = 0.10
TURN_SPEED = 0.40

FRONT_STOP = 0.80
SIDE_CLEARANCE = 0.80
CRITICAL_DISTANCE = 0.25

ROBOT_CLEARANCE = 0.48
AVOID_DISTANCE = 0.60

SENSOR_TIMEOUT = 2.0


def angle_error(target, current):
    return math.atan2(
        math.sin(target - current),
        math.cos(target - current)
    )


def nearest_distance(msg):
    values = []

    for value in msg.ranges:
        if math.isinf(value) and value > 0:
            values.append(msg.range_max)

        elif (
            math.isfinite(value)
            and msg.range_min <= value <= msg.range_max
        ):
            values.append(value)

    return min(values) if values else None


class ObstacleAvoid(Node):

    def __init__(self):
        super().__init__('obstacle_avoid')

        self.cmd_pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.info_pub = self.create_publisher(
            String, '/obstacle_info', 10
        )

        self.create_subscription(
            LaserScan,
            '/scan',
            self.front_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            LaserScan,
            '/sonar_left',
            self.left_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            LaserScan,
            '/sonar_right',
            self.right_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.front = None
        self.left = None
        self.right = None

        self.odom_x = None
        self.odom_y = None
        self.yaw = None

        self.x = None
        self.y = None

        self.sensor_times = {}
        self.odom_time = None

        self.state = 'WAIT'

        self.avoid_side = None
        self.avoid_start_x = None
        self.avoid_start_y = None

        self.wall_side = None

        self.create_timer(
            0.1,
            self.control_loop
        )

        self.get_logger().info(
            'Autonomous Mecanum navigation started'
        )

    # --------------------------------------------------
    # SENSOR CALLBACKS
    # --------------------------------------------------

    def front_callback(self, msg):
        self.front = nearest_distance(msg)
        self.sensor_times['front'] = time.monotonic()

    def left_callback(self, msg):
        self.left = nearest_distance(msg)
        self.sensor_times['left'] = time.monotonic()

    def right_callback(self, msg):
        self.right = nearest_distance(msg)
        self.sensor_times['right'] = time.monotonic()

    def odom_callback(self, msg):

        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        # Gazebo odometry starts near (0, 0).
        # Convert to the world coordinates used by our map.
        self.x = START_X + self.odom_x
        self.y = START_Y + self.odom_y

        self.odom_time = time.monotonic()

    # --------------------------------------------------
    # DATA VALIDATION
    # --------------------------------------------------

    def ready(self):

        now = time.monotonic()

        if self.odom_time is None:
            return False

        if now - self.odom_time > SENSOR_TIMEOUT:
            return False

        sensors = {
            'front': self.front,
            'left': self.left,
            'right': self.right
        }

        for name, value in sensors.items():

            if value is None:
                return False

            stamp = self.sensor_times.get(name)

            if stamp is None:
                return False

            if now - stamp > SENSOR_TIMEOUT:
                return False

        return True

    # --------------------------------------------------
    # PUBLISH ROBOT COMMANDS
    # --------------------------------------------------

    def publish(
        self,
        forward=0.0,
        sideways=0.0,
        turn=0.0,
        note=''
    ):

        cmd = Twist()

        cmd.linear.x = float(forward)
        cmd.linear.y = float(sideways)
        cmd.angular.z = float(turn)

        self.cmd_pub.publish(cmd)

        info = String()

        info.data = (
            f'State: {self.state} | '
            f'World position: ({self.x}, {self.y}) | '
            f'Front: {self.front} m | '
            f'Left: {self.left} m | '
            f'Right: {self.right} m | '
            f'{note}'
        )

        self.info_pub.publish(info)

    # --------------------------------------------------
    # GOAL CHECK
    # --------------------------------------------------

    def goal_reached(self):

        distance = math.hypot(
            GOAL_X - self.x,
            GOAL_Y - self.y
        )

        return distance <= GOAL_TOLERANCE

    # --------------------------------------------------
    # CHOOSE OBSTACLE AVOIDANCE DIRECTION
    # --------------------------------------------------

    def choose_side(self):

        if (
            self.left < CRITICAL_DISTANCE
            and self.right < CRITICAL_DISTANCE
        ):
            return None

        if self.left >= self.right:
            return 'LEFT'

        return 'RIGHT'

    # --------------------------------------------------
    # START SIDEWAYS AVOIDANCE
    # --------------------------------------------------

    def start_avoidance(self):

        self.avoid_side = self.choose_side()

        if self.avoid_side is None:
            self.state = 'BLOCKED'
            return

        self.avoid_start_x = self.x
        self.avoid_start_y = self.y

        self.state = 'AVOIDING'

    # --------------------------------------------------
    # SIDEWAYS DISTANCE USING ODOMETRY
    # --------------------------------------------------

    def sideways_distance(self):

        return math.hypot(
            self.x - self.avoid_start_x,
            self.y - self.avoid_start_y
        )

    # --------------------------------------------------
    # WALL FOLLOWING
    # --------------------------------------------------

    def follow_wall(self):

        if self.wall_side == 'LEFT':

            error = SIDE_CLEARANCE - self.left

            sideways = max(
                -SIDEWAYS_SPEED,
                min(SIDEWAYS_SPEED, -0.5 * error)
            )

        elif self.wall_side == 'RIGHT':

            error = SIDE_CLEARANCE - self.right

            sideways = max(
                -SIDEWAYS_SPEED,
                min(SIDEWAYS_SPEED, 0.5 * error)
            )

        else:
            sideways = 0.0

        self.publish(
            forward=FORWARD_SPEED,
            sideways=sideways,
            note='Following wall'
        )

    # --------------------------------------------------
    # MAIN NAVIGATION CONTROLLER
    # --------------------------------------------------

    def control_loop(self):

        # Stop if sensor data is missing or outdated.
        if not self.ready():

            self.state = 'WAIT'

            self.publish(
                note='Waiting for valid sensor and odometry data'
            )

            return

        # Stop permanently after reaching the goal.
        if self.state == 'GOAL':

            self.publish(
                note='Goal reached'
            )

            return

        if self.goal_reached():

            self.state = 'GOAL'

            self.publish(
                note='Goal reached successfully'
            )

            return

        # Handle blocked condition.
        if self.state == 'BLOCKED':

            self.publish(
                note='Stopped: insufficient clearance'
            )

            return

        # --------------------------------------------------
        # SIDEWAYS OBSTACLE AVOIDANCE
        # --------------------------------------------------

        if self.state == 'AVOIDING':

            if self.sideways_distance() >= AVOID_DISTANCE:

                self.state = 'GOAL_NAV'

                self.publish(
                    note='Sideways avoidance completed'
                )

                return

            if self.avoid_side == 'LEFT':

                if self.left <= CRITICAL_DISTANCE:

                    self.state = 'BLOCKED'

                    self.publish(
                        note='Left side blocked'
                    )

                    return

                self.publish(
                    sideways=SIDEWAYS_SPEED,
                    note='Moving sideways left'
                )

            else:

                if self.right <= CRITICAL_DISTANCE:

                    self.state = 'BLOCKED'

                    self.publish(
                        note='Right side blocked'
                    )

                    return

                self.publish(
                    sideways=-SIDEWAYS_SPEED,
                    note='Moving sideways right'
                )

            return

        # --------------------------------------------------
        # FRONT OBSTACLE DETECTION
        # --------------------------------------------------

        if self.front <= FRONT_STOP:

            self.state = 'STOPPED'

            self.publish(
                note='Obstacle detected within 0.8 m'
            )

            self.start_avoidance()

            return

        # --------------------------------------------------
        # GOAL NAVIGATION
        # --------------------------------------------------

        desired_yaw = math.atan2(
            GOAL_Y - self.y,
            GOAL_X - self.x
        )

        error = angle_error(
            desired_yaw,
            self.yaw
        )

        if abs(error) > 0.15:

            self.state = 'GOAL_NAV'

            turn = max(
                -TURN_SPEED,
                min(TURN_SPEED, error)
            )

            self.publish(
                turn=turn,
                note='Turning toward goal'
            )

            return

        # --------------------------------------------------
        # WALL DETECTION
        # --------------------------------------------------

        if self.left < SIDE_CLEARANCE:

            self.wall_side = 'LEFT'

            self.state = 'WALL_FOLLOW'

            self.follow_wall()

            return

        if self.right < SIDE_CLEARANCE:

            self.wall_side = 'RIGHT'

            self.state = 'WALL_FOLLOW'

            self.follow_wall()

            return

        # --------------------------------------------------
        # NORMAL FORWARD MOVEMENT
        # --------------------------------------------------

        self.wall_side = None

        self.state = 'FORWARD'

        self.publish(
            forward=FORWARD_SPEED,
            note='Moving toward goal'
        )


# --------------------------------------------------
# MAIN
# --------------------------------------------------

def main(args=None):

    rclpy.init(args=args)

    node = ObstacleAvoid()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if rclpy.ok():
            node.publish(
                note='Stopping robot'
            )

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
