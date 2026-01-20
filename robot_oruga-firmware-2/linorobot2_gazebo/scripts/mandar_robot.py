#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import math

def euler_to_quaternion(yaw):
    """Convierte un ángulo en grados a Cuaternio para ROS"""
    yaw_rad = math.radians(float(yaw))
    return [0.0, 0.0, math.sin(yaw_rad/2.0), math.cos(yaw_rad/2.0)]

class GoalSender(Node):
    def __init__(self):
        super().__init__('goal_sender')
        self.publisher_ = self.create_publisher(PoseStamped, '/goal_pose', 10)

    def send_goal(self, x, y, theta):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        
        # Posición
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        
        # Orientación (Ángulo)
        q = euler_to_quaternion(theta)
        msg.pose.orientation.x = q[0]
        msg.pose.orientation.y = q[1]
        msg.pose.orientation.z = q[2]
        msg.pose.orientation.w = q[3]

        # Publicar
        self.publisher_.publish(msg)
        self.get_logger().info(f'🚀 Enviando robot a: X={x}, Y={y}, Ángulo={theta}°')

def main():
    if len(sys.argv) < 3:
        print("Uso: python3 mandar_robot.py [X] [Y] [Angulo_Grados_Opcional]")
        print("Ejemplo: python3 mandar_robot.py 2.5 -1.0 90")
        return

    rclpy.init()
    node = GoalSender()
    
    x = sys.argv[1]
    y = sys.argv[2]
    theta = sys.argv[3] if len(sys.argv) > 3 else 0.0
    
    # Esperamos un momento para asegurar la conexión
    import time
    time.sleep(0.5)
    
    node.send_goal(x, y, theta)
    
    # Damos tiempo a que el mensaje salga
    time.sleep(0.5)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()