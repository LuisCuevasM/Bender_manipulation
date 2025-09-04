#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String
from geometry_msgs.msg import Twist
import serial


class SerialROSNode(Node):
    def __init__(self):
        super().__init__('serial_shoulder_node')

        # Parámetros
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)

        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baudrate').get_parameter_value().integer_value

        # Serial
        self.ser = serial.Serial(port, baud)

        # Publishers
        self.pub_angle = self.create_publisher(Float32, 'shoulder/angle', 10)

        # Subscriber
        self.sub_cmd = self.create_subscription(Twist, 'shoulder/cmd_vel', self.send_cmd, 10)

        self.get_logger().info("Listo: sub 'shoulder/cmd_vel' → envía 'v' o 'r' y publica 'shoulder/angle'.")

    def send_cmd(self, msg: Twist):
        vel = msg.angular.x

        cmd_serial = f"v {vel}\n".encode('utf-8')
        self.ser.write(cmd_serial)
        #self.get_logger().info(cmd_serial)

        line = self.ser.readline().decode('utf-8', errors='ignore').strip()
        self.get_logger().info(line)

        if line:
            try:
                angle_value = float(line)
                self.pub_angle.publish(Float32(data=angle_value))
            except ValueError:
                pass

def main():
    rclpy.init()
    node = SerialROSNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
