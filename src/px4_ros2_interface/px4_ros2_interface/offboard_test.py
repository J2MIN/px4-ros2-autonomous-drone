import rclpy
from rclpy.node import Node

from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import TrajectorySetpoint


class OffboardTest(Node):

    def __init__(self):
        super().__init__('offboard_test')

        self.offboard_control_mode_publisher = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            10
        )

        self.trajectory_setpoint_publisher = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            10
        )

        self.timer = self.create_timer(0.1, self.timer_callback)

        self.get_logger().info('Offboard test node started')

    def timer_callback(self):
        timestamp = int(self.get_clock().now().nanoseconds / 1000)

        offboard_msg = OffboardControlMode()
        offboard_msg.position = True
        offboard_msg.velocity = False
        offboard_msg.acceleration = False
        offboard_msg.attitude = False
        offboard_msg.body_rate = False
        offboard_msg.thrust_and_torque = False
        offboard_msg.direct_actuator = False
        offboard_msg.timestamp = timestamp

        self.offboard_control_mode_publisher.publish(offboard_msg)

        trajectory_msg = TrajectorySetpoint()
        trajectory_msg.position = [0.0, 0.0, 0.0]
        trajectory_msg.yaw = 0.0
        trajectory_msg.timestamp = timestamp

        self.trajectory_setpoint_publisher.publish(trajectory_msg)

        self.get_logger().info('Publishing OffboardControlMode and TrajectorySetpoint')


def main(args=None):
    rclpy.init(args=args)

    node = OffboardTest()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
