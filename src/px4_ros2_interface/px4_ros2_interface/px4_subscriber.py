import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from px4_msgs.msg import VehicleAttitude
from px4_msgs.msg import VehicleLocalPosition
from px4_msgs.msg import VehicleStatus


class PX4Subscriber(Node):

    def __init__(self):
        super().__init__('px4_subscriber')

        self.attitude_sub = self.create_subscription(
            VehicleAttitude,
            '/fmu/out/vehicle_attitude',
            self.attitude_callback,
            qos_profile_sensor_data
        )

        self.local_position_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.local_position_callback,
            qos_profile_sensor_data
        )

        self.status_sub = self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v1',
            self.status_callback,
            qos_profile_sensor_data
        )

    def attitude_callback(self, msg):
        self.get_logger().info(
            f'Attitude q: {msg.q}'
        )

    def local_position_callback(self, msg):
        self.get_logger().info(
            f'Local Position x={msg.x:.2f}, y={msg.y:.2f}, z={msg.z:.2f}'
        )

    def status_callback(self, msg):
        self.get_logger().info(
            f'Nav state: {msg.nav_state}, Arming state: {msg.arming_state}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = PX4Subscriber()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()